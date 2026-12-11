module de2_vision_soc #(
    parameter integer MOTOR_STEP_CYCLES = 50_000_000,
    parameter integer CAMERA_BIT_CYCLES = 5208,
    parameter integer CYCLES_PER_MS = 50000,
    parameter integer ZIG_BIT_CYCLES = 868   // 50 MHz / 57,600 baud, both directions
) (
    input wire CLOCK_50, input wire [0:0] KEY, input wire [17:17] SW,
    output wire [5:0] LEDR,
    input wire CAM_RX, output wire CAM_TX,
    input wire DXL_RX, output wire DXL_TX, output wire DXL_TX_EN,
    input wire ZIG_RX, output wire ZIG_TX
);
    localparam RAM_ADDR_BITS = 12;
    logic prog_meta = 0, program_hold = 0;
    logic key_meta = 0, resetn = 0;
    always_ff @(posedge CLOCK_50) begin
        key_meta <= KEY[0];
        prog_meta <= SW[17];
        program_hold <= prog_meta;
        resetn <= key_meta && !program_hold;
    end

    wire valid, trap;
    logic ready;
    wire [31:0] addr, wdata;
    wire [3:0] wstrb;
    wire [31:0] rdata;
    wire [31:0] fetch_pc, fetch_word;
    wire fetch_en;
    rv32_core #(.RAM_ADDR_BITS(RAM_ADDR_BITS)) cpu(.clk(CLOCK_50), .resetn(resetn), .trap(trap), .valid(valid),
                  .fetch_pc(fetch_pc), .fetch_en(fetch_en), .fetch_word(fetch_word),
                  .ready(ready), .addr(addr), .wdata(wdata), .wstrb(wstrb), .rdata(rdata));
    wire ram_select = addr[31:RAM_ADDR_BITS+2] == 0;
    wire io_select = addr[31:6] == (32'h10000000 >> 6);
    wire [3:0] regno = addr[5:2];
    logic motor_busy;
    // Backpressure consecutive submissions; a descriptor cannot overwrite an in-flight command.
    wire motor_stall = io_select && regno == 6 && wstrb == 4'hf && motor_busy;
    wire access_bus = resetn && valid && !ready && !motor_stall;
    wire io_read = access_bus && io_select && wstrb == 0;
    wire io_write = access_bus && io_select && wstrb == 4'hf;
    wire [31:0] ram_out;
    logic [31:0] io_out;
    logic ram_response;
    rv32_program_ram #(.ADDR_BITS(RAM_ADDR_BITS)) program_ram(.clk(CLOCK_50), .hold(program_hold && !resetn), .addr(addr[RAM_ADDR_BITS+1:2]),
        .fetch_en(fetch_en), .fetch_addr(fetch_pc[RAM_ADDR_BITS+1:2]), .fetch_word(fetch_word),
        .we(access_bus && ram_select ? wstrb : 4'b0000), .wd(wdata), .q(ram_out));
    always_ff @(posedge CLOCK_50) begin
        ready <= access_bus;
        if (access_bus) ram_response <= ram_select;
    end
    assign rdata = ram_response ? ram_out : io_out;

    logic [$clog2(CYCLES_PER_MS)-1:0] sub_ms;
    logic [31:0] millis;
    always_ff @(posedge CLOCK_50) begin
        if (!resetn) begin
            sub_ms <= 0;
            millis <= 0;
        end else if (sub_ms == CYCLES_PER_MS-1) begin
            sub_ms <= 0;
            millis <= millis + 1'b1;
        end else sub_ms <= sub_ms + 1'b1;
    end

    wire tx_ready, rx_valid, rx_error;
    wire [7:0] rx_byte;
    wire pop = io_read && regno == 1;
    logic rx_full, rx_fault;
    logic [7:0] rx_hold;
    dxl_uart_half_duplex #(.BIT_CYCLES(CAMERA_BIT_CYCLES)) camera_uart (
        .clk(CLOCK_50), .rst_n(resetn), .tx_valid(io_write && regno == 1),
        .tx_data(wdata[7:0]), .tx_ready(tx_ready), .tx_last(1'b1),
        .uart_tx(CAM_TX), .uart_rx(CAM_RX), .tx_en(),
        .rx_valid(rx_valid), .rx_data(rx_byte), .rx_frame_error(rx_error)
    );
    always_ff @(posedge CLOCK_50) begin
        if (!resetn) begin
            rx_full <= 0;
            rx_fault <= 0;
            rx_hold <= 0;
        end else begin
            if (pop) rx_full <= 0;
            if (io_write && regno == 0) rx_fault <= 0;
            if (rx_valid) begin
                rx_hold <= rx_byte;
                rx_full <= 1;
            end
            if (rx_error || (rx_valid && rx_full && !pop)) rx_fault <= 1;
        end
    end

    wire zig_available;
    wire [8:0] zig_data;
    wire [31:0] zig_stamp, zig_errors;
    zig_uart_rx #(.BIT_CYCLES(ZIG_BIT_CYCLES)) zig (
        .clk(CLOCK_50), .rst_n(resetn), .rx(ZIG_RX), .millis(millis),
        .pop(io_read && regno == 9), .available(zig_available), .data(zig_data),
        .last_stamp(zig_stamp), .errors(zig_errors)
    );

    // An independent TX instance keeps the command receiver active during telemetry.
    wire status_ready;
    dxl_uart_half_duplex #(.BIT_CYCLES(ZIG_BIT_CYCLES)) zig_tx_uart (
        .clk(CLOCK_50), .rst_n(resetn), .uart_rx(1'b1), .uart_tx(ZIG_TX),
        .tx_valid(io_write && regno == 14), .tx_data(wdata[7:0]), .tx_last(1'b1),
        .tx_ready(status_ready), .tx_en(), .rx_valid(), .rx_data(), .rx_frame_error()
    );

    logic [9:0] target;
    logic [1:0] indicators;
    logic pair_enable;
    logic [7:0] pair_first, pair_second;
    logic [31:0] payload, command_data;
    logic [7:0] command_id, command_addr;
    logic [2:0] command_size;
    logic motor_request, rejected;
    logic command_read;
    wire [15:0] motor_word;
    wire accepted, completed, replied;
    wire [7:0] motor_error;
    wire valid_descriptor = wdata[31:20] == 0 && wdata[18:16] <= 4 && wdata[7:0] <= 253 &&
                            (!wdata[19] || wdata[18:16] == 2);
    wire pair_conflict = pair_enable && wdata[18:16] != 0 &&
                         (wdata[7:0] == pair_first || wdata[7:0] == pair_second);
    always_ff @(posedge CLOCK_50) begin
        if (!resetn) begin
            target <= 10'd512;
            indicators <= 0;
            pair_enable <= 0;
            pair_first <= 1;
            pair_second <= 2;
            payload <= 0;
            command_data <= 0;
            command_id <= 0;
            command_addr <= 0;
            command_size <= 0;
            command_read <= 0;
            motor_request <= 0;
            motor_busy <= 0;
            rejected <= 0;
        end else begin
            if (accepted) motor_request <= 0;
            if (completed) motor_busy <= 0;
            if (io_write) begin
            case (regno)
                3: if (wdata >= 357 && wdata <= 667) begin
                    target <= wdata[9:0];
                    pair_enable <= 1; // Compatibility with existing vision HEX.
                end
                4: indicators <= wdata[1:0];
                5: payload <= wdata;
                6: begin
                    command_id <= wdata[7:0];
                    rejected <= !valid_descriptor || pair_conflict;
                    if (valid_descriptor && !pair_conflict) begin
                        command_addr <= wdata[15:8];
                        command_size <= wdata[18:16];
                        command_read <= wdata[19];
                        command_data <= payload;
                        motor_request <= 1;
                        motor_busy <= 1;
                    end
                end
                7: if (!pair_enable && !motor_busy && wdata[31:16] == 0 &&
                       wdata[7:0] <= 253 && wdata[15:8] <= 253 && wdata[7:0] != wdata[15:8]) begin
                    pair_first <= wdata[7:0];
                    pair_second <= wdata[15:8];
                    pair_enable <= 1;
                end
                default: ;
            endcase
            end
        end
        case (regno)
            0: io_out <= {29'd0, rx_fault, rx_full, tx_ready};
            1: io_out <= {24'd0, rx_hold};
            2: io_out <= millis;
            6: io_out <= {8'd0, command_id, rejected ? 8'd0 : motor_error, 5'd0,
                          rejected, replied && !rejected, motor_busy};
            7: io_out <= {15'd0, pair_enable, pair_second, pair_first};
            8: io_out <= {31'd0, zig_available};
            9: io_out <= {23'd0, zig_data};
            10: io_out <= zig_stamp;
            11: io_out <= zig_errors;
            12: io_out <= 32'h5A494701; // ZIG UART interface version 1
            13: io_out <= {31'h535401, status_ready}; // capability and TX-ready bit
            15: io_out <= {16'h4158, motor_word}; // AX READ capability and last response
            default: io_out <= 0;
        endcase
    end
    assign LEDR[5:3] = {trap, indicators};
    ax12a_motion #(.STEP_CYCLES(MOTOR_STEP_CYCLES), .USE_EXTERNAL_GOAL(1'b1)) motors (
        .CLOCK_50(CLOCK_50), .KEY(resetn), .requested_position(target), .LEDR(LEDR[2:0]),
        .pair_enable(pair_enable), .pair_first(pair_first), .pair_second(pair_second),
        .direct_req(motor_request), .direct_id(command_id), .direct_addr(command_addr),
        .direct_size(command_size), .direct_data(command_data), .direct_accept(accepted),
        .direct_done(completed), .direct_reply(replied), .direct_error(motor_error),
        .direct_read(command_read), .direct_word(motor_word),
        .DXL_TX(DXL_TX), .DXL_RX(DXL_RX), .DXL_TX_EN(DXL_TX_EN)
    );
endmodule
