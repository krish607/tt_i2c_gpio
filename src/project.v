`default_nettype none

// ============================================================
// Register file: shared by I2C and UART
// ============================================================
module gpio_regs (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       wr_en,
    input  wire [7:0] wr_addr,
    input  wire [7:0] wr_data,
    input  wire [7:0] ra_addr,
    input  wire [7:0] rb_addr,
    input  wire [7:0] rc_addr,
    output wire [7:0] ra_data,
    output wire [7:0] rb_data,
    output wire [7:0] rc_data,
    input  wire [6:0] pins_in,
    input  wire [2:0] ext_in,
    output wire [6:0] gpio_o,
    output wire [6:0] gpio_oe,
    output wire       irq
);
    reg [6:0] in_m, in_s, in_p;
    reg [2:0] ex_m, ex_s, ex_p;
    reg [6:0] out_r, dir_r;
    reg       irq_r;

    // change on a pin we are NOT driving, or on an input-only pin
    wire change = (|((in_s ^ in_p) & ~dir_r)) | (|(ex_s ^ ex_p));

    always @(posedge clk) begin
        if (!rst_n) begin
            in_m <= 7'd0; in_s <= 7'd0; in_p <= 7'd0;
            ex_m <= 3'd0; ex_s <= 3'd0; ex_p <= 3'd0;
            out_r <= 7'd0; dir_r <= 7'd0; irq_r <= 1'b0;
        end else begin
            in_m <= pins_in; in_s <= in_m; in_p <= in_s;
            ex_m <= ext_in;  ex_s <= ex_m; ex_p <= ex_s;

            if (change)
                irq_r <= 1'b1;
            else if (wr_en && wr_addr == 8'h04 && wr_data[0])
                irq_r <= 1'b0;

            if (wr_en) begin
                case (wr_addr)
                    8'h01:   out_r <= wr_data[6:0];
                    8'h02:   dir_r <= wr_data[6:0];
                    default: ;
                endcase
            end
        end
    end

    function [7:0] rd(input [7:0] a, input [6:0] i, input [6:0] o,
                      input [6:0] d, input [2:0] e, input q);
        case (a)
            8'h00:   rd = {1'b0, i};
            8'h01:   rd = {1'b0, o};
            8'h02:   rd = {1'b0, d};
            8'h03:   rd = {5'b0, e};
            8'h04:   rd = {7'b0, q};
            default: rd = 8'h00;
        endcase
    endfunction

    assign ra_data = rd(ra_addr, in_s, out_r, dir_r, ex_s, irq_r);
    assign rb_data = rd(rb_addr, in_s, out_r, dir_r, ex_s, irq_r);
    assign rc_data = rd(rc_addr, in_s, out_r, dir_r, ex_s, irq_r);

    assign gpio_o  = out_r;
    assign gpio_oe = dir_r;
    assign irq     = irq_r;
endmodule


// ============================================================
// I2C slave
// ============================================================
module i2c_slave (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       scl_i,
    input  wire       sda_i,
    input  wire [6:0] dev_addr,
    output wire       sda_oe,          // 1 = pull SDA low
    output reg        wr_en,
    output reg  [7:0] wr_addr,
    output reg  [7:0] wr_data,
    output wire [7:0] ra_addr,
    output wire [7:0] rb_addr,
    input  wire [7:0] ra_data,
    input  wire [7:0] rb_data
);
    reg [1:0] scl_sr, sda_sr;
    reg       scl_d, sda_d;
    wire scl_s = scl_sr[1];
    wire sda_s = sda_sr[1];

    always @(posedge clk) begin
        if (!rst_n) begin
            scl_sr <= 2'b11; sda_sr <= 2'b11;
            scl_d <= 1'b1;   sda_d <= 1'b1;
        end else begin
            scl_sr <= {scl_sr[0], scl_i};
            sda_sr <= {sda_sr[0], sda_i};
            scl_d  <= scl_s;
            sda_d  <= sda_s;
        end
    end

    wire scl_rise = scl_s & ~scl_d;
    wire scl_fall = ~scl_s & scl_d;
    wire start    = scl_s & sda_d & ~sda_s;
    wire stop     = scl_s & ~sda_d & sda_s;

    localparam S_IDLE = 3'd0, S_RX = 3'd1, S_ACK_SET = 3'd2,
               S_ACK_HOLD = 3'd3, S_TX = 3'd4, S_ACK_IN = 3'd5;

    reg [2:0] state;
    reg [3:0] bitcnt;
    reg [7:0] shreg, ptr;
    reg       rw, addr_phase, ptr_phase, ack_flag, sda_low, m_nack;

    wire [7:0] rx_byte = {shreg[6:0], sda_s};

    assign ra_addr = ptr;
    assign rb_addr = ptr + 8'd1;
    wire [7:0] rd_cur  = ra_data;
    wire [7:0] rd_next = rb_data;

    always @(posedge clk) begin
        wr_en <= 1'b0;
        if (!rst_n) begin
            state <= S_IDLE; bitcnt <= 4'd0; shreg <= 8'd0; ptr <= 8'd0;
            rw <= 1'b0; addr_phase <= 1'b0; ptr_phase <= 1'b0;
            ack_flag <= 1'b0; sda_low <= 1'b0; m_nack <= 1'b0;
            wr_addr <= 8'd0; wr_data <= 8'd0;
        end else if (start) begin
            state <= S_RX; bitcnt <= 4'd0;
            addr_phase <= 1'b1; ptr_phase <= 1'b0; sda_low <= 1'b0;
        end else if (stop) begin
            state <= S_IDLE; sda_low <= 1'b0;
        end else begin
            case (state)
                S_IDLE: ;

                S_RX: if (scl_rise) begin
                    shreg <= rx_byte;
                    if (bitcnt == 4'd7) begin
                        bitcnt <= 4'd0;
                        state  <= S_ACK_SET;
                        if (addr_phase) begin
                            ack_flag   <= (shreg[6:0] == dev_addr);
                            rw         <= sda_s;
                            addr_phase <= 1'b0;
                            ptr_phase  <= ~sda_s;
                        end else if (ptr_phase) begin
                            ptr       <= rx_byte;
                            ptr_phase <= 1'b0;
                            ack_flag  <= 1'b1;
                        end else begin
                            wr_en    <= 1'b1;
                            wr_addr  <= ptr;
                            wr_data  <= rx_byte;
                            ptr      <= ptr + 8'd1;
                            ack_flag <= 1'b1;
                        end
                    end else
                        bitcnt <= bitcnt + 4'd1;
                end

                S_ACK_SET: if (scl_fall) begin
                    sda_low <= ack_flag;
                    state   <= S_ACK_HOLD;
                end

                S_ACK_HOLD: if (scl_fall) begin
                    if (!ack_flag) begin
                        sda_low <= 1'b0; state <= S_IDLE;
                    end else if (rw) begin
                        shreg <= rd_cur; sda_low <= ~rd_cur[7];
                        bitcnt <= 4'd0;  state <= S_TX;
                    end else begin
                        sda_low <= 1'b0; bitcnt <= 4'd0; state <= S_RX;
                    end
                end

                S_TX: if (scl_fall) begin
                    if (bitcnt == 4'd7) begin
                        sda_low <= 1'b0; state <= S_ACK_IN;
                    end else begin
                        shreg   <= {shreg[6:0], 1'b0};
                        sda_low <= ~shreg[6];
                        bitcnt  <= bitcnt + 4'd1;
                    end
                end

                S_ACK_IN: begin
                    if (scl_rise) m_nack <= sda_s;
                    if (scl_fall) begin
                        if (!m_nack) begin
                            ptr <= ptr + 8'd1;
                            shreg <= rd_next; sda_low <= ~rd_next[7];
                            bitcnt <= 4'd0;   state <= S_TX;
                        end else
                            state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign sda_oe = sda_low;
endmodule


// ============================================================
// UART receiver, 8N1
// ============================================================
module uart_rx #(
    parameter CLKS_PER_BIT = 87
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output reg        valid,
    output reg  [7:0] data
);
    localparam IDLE = 2'd0, START = 2'd1, DATA = 2'd2, STOP = 2'd3;

    reg [1:0] sync;
    reg [1:0] st;
    reg [6:0] cnt;
    reg [2:0] idx;
    reg [7:0] sh;
    wire rx_s = sync[1];

    always @(posedge clk) begin
        if (!rst_n) begin
            sync <= 2'b11; st <= IDLE; cnt <= 7'd0; idx <= 3'd0;
            sh <= 8'd0; valid <= 1'b0; data <= 8'd0;
        end else begin
            sync  <= {sync[0], rx};
            valid <= 1'b0;
            case (st)
                IDLE: if (!rx_s) begin
                    st <= START; cnt <= 7'd0;
                end

                START: begin
                    if (cnt == (CLKS_PER_BIT / 2) - 1) begin
                        cnt <= 7'd0;
                        if (!rx_s) begin st <= DATA; idx <= 3'd0; end
                        else st <= IDLE;
                    end else
                        cnt <= cnt + 7'd1;
                end

                DATA: begin
                    if (cnt == CLKS_PER_BIT - 1) begin
                        cnt <= 7'd0;
                        sh  <= {rx_s, sh[7:1]};
                        if (idx == 3'd7) st <= STOP;
                        else idx <= idx + 3'd1;
                    end else
                        cnt <= cnt + 7'd1;
                end

                STOP: begin
                    if (cnt == CLKS_PER_BIT - 1) begin
                        cnt <= 7'd0;
                        if (rx_s) begin valid <= 1'b1; data <= sh; end
                        st <= IDLE;
                    end else
                        cnt <= cnt + 7'd1;
                end
            endcase
        end
    end
endmodule


// ============================================================
// UART transmitter, 8N1
// ============================================================
module uart_tx #(
    parameter CLKS_PER_BIT = 87
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy
);
    reg        active;
    reg [6:0]  cnt;
    reg [3:0]  bitidx;
    reg [9:0]  frame;       // [0]=start, [8:1]=data LSB first, [9]=stop

    assign busy = active;

    always @(posedge clk) begin
        if (!rst_n) begin
            tx <= 1'b1; active <= 1'b0; cnt <= 7'd0;
            bitidx <= 4'd0; frame <= 10'h3FF;
        end else if (!active) begin
            tx <= 1'b1;
            if (start) begin
                frame  <= {1'b1, data, 1'b0};
                active <= 1'b1;
                cnt    <= 7'd0;
                bitidx <= 4'd0;
                tx     <= 1'b0;
            end
        end else begin
            if (cnt == CLKS_PER_BIT - 1) begin
                cnt <= 7'd0;
                if (bitidx == 4'd9) begin
                    active <= 1'b0; tx <= 1'b1;
                end else begin
                    bitidx <= bitidx + 4'd1;
                    tx     <= frame[bitidx + 4'd1];
                end
            end else
                cnt <= cnt + 7'd1;
        end
    end
endmodule


// ============================================================
// UART command bridge
//   write: 0x80|reg, data      read: reg  -> reply with 1 byte
// ============================================================
module uart_bridge #(
    parameter CLKS_PER_BIT = 87
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output wire       tx,
    output reg        wr_en,
    output reg  [7:0] wr_addr,
    output reg  [7:0] wr_data,
    output wire [7:0] r_addr,
    input  wire [7:0] r_data
);
    wire       rx_valid;
    wire [7:0] rx_data;
    reg        tx_start;
    reg  [7:0] tx_data;
    wire       tx_busy;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk), .rst_n(rst_n), .rx(rx),
        .valid(rx_valid), .data(rx_data)
    );

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst_n(rst_n), .start(tx_start),
        .data(tx_data), .tx(tx), .busy(tx_busy)
    );

    assign r_addr = {1'b0, rx_data[6:0]};

    localparam B_IDLE = 1'b0, B_DATA = 1'b1;
    reg        st;
    reg  [6:0] areg;
    reg [15:0] tmo;

    always @(posedge clk) begin
        wr_en    <= 1'b0;
        tx_start <= 1'b0;
        if (!rst_n) begin
            st <= B_IDLE; areg <= 7'd0; tmo <= 16'd0;
            wr_addr <= 8'd0; wr_data <= 8'd0; tx_data <= 8'd0;
        end else if (rx_valid) begin
            tmo <= 16'd0;
            if (st == B_IDLE) begin
                if (rx_data[7]) begin
                    areg <= rx_data[6:0];
                    st   <= B_DATA;
                end else if (!tx_busy) begin
                    tx_data  <= r_data;
                    tx_start <= 1'b1;
                end
            end else begin
                wr_en   <= 1'b1;
                wr_addr <= {1'b0, areg};
                wr_data <= rx_data;
                st      <= B_IDLE;
            end
        end else if (st == B_DATA) begin
            tmo <= tmo + 16'd1;
            if (tmo == 16'hFFFF) st <= B_IDLE;
        end
    end
endmodule


// ============================================================
// Tiny Tapeout top level
// ============================================================
module tt_um_krish607_i2c_gpio (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire       sda_oe, irq, uart_tx;
    wire [6:0] gpio_o, gpio_oe;

    wire       we_i, we_u;
    wire [7:0] wa_i, wd_i, wa_u, wd_u;
    wire [7:0] ra_a, rb_a, rc_a, ra_d, rb_d, rc_d;

    wire       wr_en   = we_i | we_u;
    wire [7:0] wr_addr = we_i ? wa_i : wa_u;     // I2C wins a tie
    wire [7:0] wr_data = we_i ? wd_i : wd_u;

    i2c_slave i2c (
        .clk(clk), .rst_n(rst_n),
        .scl_i(ui_in[0]), .sda_i(uio_in[7]),
        .dev_addr({5'b01000, ui_in[3:2]}),       // 0x20 to 0x23
        .sda_oe(sda_oe),
        .wr_en(we_i), .wr_addr(wa_i), .wr_data(wd_i),
        .ra_addr(ra_a), .rb_addr(rb_a),
        .ra_data(ra_d), .rb_data(rb_d)
    );

    uart_bridge #(.CLKS_PER_BIT(87)) uart (
        .clk(clk), .rst_n(rst_n),
        .rx(ui_in[1]), .tx(uart_tx),
        .wr_en(we_u), .wr_addr(wa_u), .wr_data(wd_u),
        .r_addr(rc_a), .r_data(rc_d)
    );

    gpio_regs regs (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .ra_addr(ra_a), .rb_addr(rb_a), .rc_addr(rc_a),
        .ra_data(ra_d), .rb_data(rb_d), .rc_data(rc_d),
        .pins_in(uio_in[6:0]), .ext_in(ui_in[6:4]),
        .gpio_o(gpio_o), .gpio_oe(gpio_oe), .irq(irq)
    );

    // SDA is open-drain: value 0, and the enable pulls the line low
    assign uio_out = {1'b0, gpio_o};
    assign uio_oe  = {sda_oe, gpio_oe};
    assign uo_out  = {6'b0, irq, uart_tx};

    wire _unused = &{ena, ui_in[7], 1'b0};
endmodule
