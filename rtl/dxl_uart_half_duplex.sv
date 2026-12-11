// AX-12A UART: 50 MHz input clock, 1 Mbps, 8N1, LSB first.
module dxl_uart_half_duplex #(
    parameter integer BIT_CYCLES = 50
) (
    input  wire       clk,
    input  wire       rst_n,

    // Hold tx_valid, tx_data and tx_last until tx_ready is high at a rising edge.
    input  wire       tx_valid,
    input  wire [7:0] tx_data,
    input  wire       tx_last,   // Assert on the final byte of a packet.
    output wire       tx_ready,

    output logic [7:0] rx_data,
    output logic      rx_valid,
    output logic      rx_frame_error,

    // Connect these three signals through a level-shifted half-duplex interface.
    output wire       uart_tx,
    input  wire       uart_rx,
    output logic      tx_en      // High drives DATA, low releases DATA for RX.
);
    typedef logic [$clog2(BIT_CYCLES)-1:0] bit_count_t;
    localparam bit_count_t BIT_LAST = bit_count_t'(BIT_CYCLES-1);
    localparam bit_count_t HALF_BIT_LAST = bit_count_t'(BIT_CYCLES/2-1);

    logic [9:0] tx_shift;
    bit_count_t tx_count;
    logic [3:0] tx_bit;
    logic       tx_pending, tx_active, tx_last_byte;

    assign tx_ready = !tx_pending && !tx_active;
    assign uart_tx = tx_active ? tx_shift[0] : 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_en        <= 1'b0;
            tx_shift     <= 10'h3FF;
            tx_count     <= 6'd0;
            tx_bit       <= 4'd0;
            tx_pending   <= 1'b0;
            tx_active    <= 1'b0;
            tx_last_byte <= 1'b0;
        end else if (tx_valid && tx_ready) begin
            tx_en        <= 1'b1;
            tx_shift     <= {1'b1, tx_data, 1'b0};
            tx_last_byte <= tx_last;
            tx_pending   <= 1'b1;
        end else if (tx_pending) begin
            // Give the external driver one clock of setup before the start bit.
            tx_pending <= 1'b0;
            tx_active  <= 1'b1;
            tx_count   <= 6'd0;
            tx_bit     <= 4'd0;
        end else if (tx_active) begin
            if (tx_count == BIT_LAST) begin
                tx_count <= 6'd0;
                if (tx_bit == 4'd9) begin
                    tx_active <= 1'b0;
                    // Release the bus only after the entire stop bit.
                    if (tx_last_byte)
                        tx_en <= 1'b0;
                end else begin
                    tx_shift <= {1'b1, tx_shift[9:1]};
                    tx_bit   <= tx_bit + 1'b1;
                end
            end else begin
                tx_count <= tx_count + 1'b1;
            end
        end
    end

    logic rx_meta, rx_sync;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_meta <= 1'b1;
            rx_sync <= 1'b1;
        end else begin
            rx_meta <= uart_rx;
            rx_sync <= rx_meta;
        end
    end

    typedef enum logic [1:0] { RX_IDLE, RX_START, RX_BITS, RX_STOP } rx_state_t;
    rx_state_t rx_state;
    bit_count_t rx_count;
    logic [2:0] rx_bit;
    logic [7:0] rx_shift;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_state       <= RX_IDLE;
            rx_count       <= 6'd0;
            rx_bit         <= 3'd0;
            rx_shift       <= 8'd0;
            rx_data        <= 8'd0;
            rx_valid       <= 1'b0;
            rx_frame_error <= 1'b0;
        end else begin
            rx_valid       <= 1'b0;
            rx_frame_error <= 1'b0;
            if (tx_en || (tx_valid && tx_ready)) begin
                rx_state <= RX_IDLE;
                rx_count <= 6'd0;
            end else begin
                case (rx_state)
                    RX_IDLE: if (!rx_sync) begin
                        rx_count <= HALF_BIT_LAST;
                        rx_state <= RX_START;
                    end
                    RX_START: if (rx_count != 0) begin
                        rx_count <= rx_count - 1'b1;
                    end else if (!rx_sync) begin
                        rx_count <= BIT_LAST;
                        rx_bit   <= 3'd0;
                        rx_state <= RX_BITS;
                    end else begin
                        rx_state <= RX_IDLE;
                    end
                    RX_BITS: if (rx_count != 0) begin
                        rx_count <= rx_count - 1'b1;
                    end else begin
                        rx_count <= BIT_LAST;
                        rx_shift <= {rx_sync, rx_shift[7:1]};
                        rx_bit   <= rx_bit + 1'b1;
                        if (rx_bit == 3'd7)
                            rx_state <= RX_STOP;
                    end
                    RX_STOP: if (rx_count != 0) begin
                        rx_count <= rx_count - 1'b1;
                    end else begin
                        if (rx_sync) begin
                            rx_data  <= rx_shift;
                            rx_valid <= 1'b1;
                        end else begin
                            rx_frame_error <= 1'b1;
                        end
                        rx_state <= RX_IDLE;
                    end
                    default: rx_state <= RX_IDLE;
                endcase
            end
        end
    end
endmodule
