// Receive-only UART. Timestamp each byte at its stop bit, before the CPU reads it.
module zig_uart_rx #(parameter integer BIT_CYCLES = 868) (
    input wire clk, rst_n, rx,
    input wire [31:0] millis,
    input wire pop,
    output wire available,
    output wire [8:0] data,       // bit 8 marks a discontinuity before this byte
    output logic [31:0] last_stamp,
    output wire [31:0] errors
);
    wire byte_valid, framing_error;
    wire [7:0] rx_byte;
    dxl_uart_half_duplex #(.BIT_CYCLES(BIT_CYCLES)) uart (
        .clk(clk), .rst_n(rst_n), .uart_rx(rx), .tx_valid(1'b0), .tx_data(8'd0),
        .tx_last(1'b1), .tx_ready(), .uart_tx(), .tx_en(),
        .rx_valid(byte_valid), .rx_data(rx_byte), .rx_frame_error(framing_error)
    );

    // Eight slots; one extra pointer bit distinguishes full from empty.
    logic [3:0] wr, rd;
    logic [40:0] fifo[0:7];
    logic gap;
    logic [15:0] framing_count, dropped_count;
    assign available = wr != rd;
    wire full = wr == {~rd[3], rd[2:0]};
    wire take = pop && available;
    wire store = byte_valid && (!full || take);
    wire dropped = byte_valid && !store;
    wire [40:0] head = fifo[rd[2:0]];
    assign data = available ? head[8:0] : 9'd0;
    assign errors = {dropped_count, framing_count};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wr <= 0;
            rd <= 0;
            gap <= 0;
            last_stamp <= 0;
            framing_count <= 0;
            dropped_count <= 0;
        end else begin
            if (take) begin
                rd <= rd + 1'b1;
                last_stamp <= head[40:9];
            end
            if (store) begin
                fifo[wr[2:0]] <= {millis, gap, rx_byte};
                wr <= wr + 1'b1;
                gap <= 0;
            end
            if (framing_error || dropped) gap <= 1;
            if (framing_error && !(&framing_count)) framing_count <= framing_count + 1'b1;
            if (dropped && !(&dropped_count)) dropped_count <= dropped_count + 1'b1;
        end
    end
endmodule
