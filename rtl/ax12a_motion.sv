module ax12a_motion #(
    parameter integer STEP_CYCLES = 50_000_000,
    parameter USE_EXTERNAL_GOAL = 1'b0
) (
    input wire CLOCK_50, input wire [0:0] KEY,
    input wire [9:0] requested_position,
    input wire pair_enable, input wire [7:0] pair_first, pair_second,
    // Descriptor stays stable from request through done. Size zero is PING.
    input wire direct_req, input wire [7:0] direct_id, direct_addr,
    input wire [2:0] direct_size, input wire [31:0] direct_data,
    input wire direct_read, output logic [15:0] direct_word,
    output wire direct_accept, direct_done, output logic direct_reply,
    output logic [7:0] direct_error,
    output wire [2:0] LEDR, output wire DXL_TX, input wire DXL_RX, output wire DXL_TX_EN
);
    import ax12a_packet_pkg::*;

    // Joint Mode: center is the neutral position. Round 45 / 0.29 to 155 counts.
    localparam logic [15:0] CENTER_POSITION = 16'd512;
    localparam logic [15:0] ANGLE_OFFSET    = 16'd155;
    localparam logic [15:0] HOME_SPEED     = 16'd100; // About 11.1 rpm for the initial center move.
    localparam logic [15:0] MOVING_SPEED   = 16'd250; // Speed ceiling for tracking the profile.

    localparam int INIT_GAP_CYCLES = 100_000; // 2 ms between startup writes, including bus turnaround.
    localparam int HOME_CYCLES = 3 * STEP_CYCLES; // Allow travel to center from either mechanical limit.
    localparam int SAMPLE_CYCLES = STEP_CYCLES >= 32 ? STEP_CYCLES / 32 : 1;
    localparam int COUNT_WIDTH = $clog2(HOME_CYCLES > INIT_GAP_CYCLES ? HOME_CYCLES : INIT_GAP_CYCLES);
    typedef logic [COUNT_WIDTH-1:0] delay_count_t;
    localparam delay_count_t STEP_LAST = delay_count_t'(STEP_CYCLES - 1);
    localparam delay_count_t INIT_GAP_LAST = delay_count_t'(INIT_GAP_CYCLES - 1);
    localparam delay_count_t HOME_LAST = delay_count_t'(HOME_CYCLES - 1);
    localparam delay_count_t SAMPLE_LAST = delay_count_t'(SAMPLE_CYCLES - 1);

    // Power-up values hold the controller in reset until the pushbutton is sampled.
    logic key_meta = 1'b0;
    logic rst_n = 1'b0;
    always_ff @(posedge CLOCK_50) begin
        key_meta <= KEY[0];
        rst_n    <= key_meta;
    end

    typedef enum logic [2:0] { INIT_POSITION, INIT_TORQUE, CENTER_TO_POS, POS_TO_CENTER,
                              CENTER_TO_NEG, NEG_TO_POS } command_t;
    typedef enum logic [2:0] { WAIT_SLOT, SEND, DRAIN, PING_GAP, REPLY_WINDOW } tx_state_t;
    command_t command;
    tx_state_t tx_state;
    delay_count_t delay_remaining;
    logic [4:0] tx_index; // Longest packet is an 18-byte position/speed Sync Write.
    logic sending_ping;
    logic direct_active, ping_second;
    logic [15:0] reply_timer;
    logic last_was_pair;
    wire pair_due = pair_enable && delay_remaining == 0 && !(direct_req && last_was_pair);
    assign direct_accept = rst_n && tx_state == WAIT_SLOT && direct_req && !pair_due;
    assign direct_done = tx_state == REPLY_WINDOW && reply_timer == 0 && direct_active;
    logic [12:0] ping_gap_remaining;
    ax12a_byte_t ping_id, tx_sum;
    logic [4:0] sample_index;
    logic [15:0] goal_position;
    logic [9:0] tracked_position;
    wire tracking = USE_EXTERNAL_GOAL && command != INIT_POSITION && command != INIT_TORQUE;
    // Update only between packets. Both motor records use exactly the same sample.
    always_ff @(posedge CLOCK_50) begin
        if (!rst_n)
            tracked_position <= 10'd512;
        else if (tracking && tx_state == WAIT_SLOT && pair_due) begin
            if ({1'b0, requested_position} > tracked_position + 11'd4)
                tracked_position <= tracked_position + 10'd4;
            else if ({1'b0, tracked_position} > requested_position + 11'd4)
                tracked_position <= tracked_position - 10'd4;
            else
                tracked_position <= requested_position;
        end
    end
    wire tx_ready;
    ax12a_byte_t tx_data;

    wire torque_write = command == INIT_TORQUE;
    wire [15:0] speed_limit = command == INIT_POSITION ? HOME_SPEED : MOVING_SPEED;
    // Sync Write parameters: address, data width, (ID, data) for each motor.
    wire read_word = direct_active && direct_read;
    wire [7:0] length_field = read_word ? 8'd4 :
                              direct_active ? (direct_size == 0 ? MIN_LENGTH : 8'd3 + direct_size) :
                              sending_ping ? MIN_LENGTH :
                              packet_length(torque_write ? 8'd6 : 8'd12);
    wire [4:0] checksum_index = length_field[4:0] + 5'd3;

    // One-way half-cosine displacement in encoder counts (155 counts is about 45 degrees).
    // Entries are round(155 * (1 - cos(pi * (index + 1) / 32)) / 2).
    function automatic logic [7:0] profile_offset(input logic [4:0] index);
        case (index)
            5'd0: profile_offset = 8'd0;
            5'd1: profile_offset = 8'd1;
            5'd2: profile_offset = 8'd3;
            5'd3: profile_offset = 8'd6;
            5'd4: profile_offset = 8'd9;
            5'd5: profile_offset = 8'd13;
            5'd6: profile_offset = 8'd18;
            5'd7: profile_offset = 8'd23;
            5'd8: profile_offset = 8'd28;
            5'd9: profile_offset = 8'd34;
            5'd10: profile_offset = 8'd41;
            5'd11: profile_offset = 8'd48;
            5'd12: profile_offset = 8'd55;
            5'd13: profile_offset = 8'd62;
            5'd14: profile_offset = 8'd70;
            5'd15: profile_offset = 8'd78;
            5'd16: profile_offset = 8'd85;
            5'd17: profile_offset = 8'd93;
            5'd18: profile_offset = 8'd100;
            5'd19: profile_offset = 8'd107;
            5'd20: profile_offset = 8'd114;
            5'd21: profile_offset = 8'd121;
            5'd22: profile_offset = 8'd127;
            5'd23: profile_offset = 8'd132;
            5'd24: profile_offset = 8'd137;
            5'd25: profile_offset = 8'd142;
            5'd26: profile_offset = 8'd146;
            5'd27: profile_offset = 8'd149;
            5'd28: profile_offset = 8'd152;
            5'd29: profile_offset = 8'd154;
            5'd30: profile_offset = 8'd155;
            default: profile_offset = 8'd155; // sample 32
        endcase
    endfunction
    wire [15:0] offset = {8'd0, profile_offset(sample_index)};

    always_comb begin
        case (command)
            CENTER_TO_POS: goal_position = CENTER_POSITION + offset;
            POS_TO_CENTER: goal_position = CENTER_POSITION + ANGLE_OFFSET - offset;
            CENTER_TO_NEG: goal_position = CENTER_POSITION - offset;
            NEG_TO_POS:    goal_position = CENTER_POSITION - ANGLE_OFFSET + (offset << 1);
            default:       goal_position = CENTER_POSITION;
        endcase
        if (tracking)
            goal_position = {6'd0, tracked_position};
    end

    always_comb begin
        if (tx_index == checksum_index) begin
            tx_data = ~tx_sum;
        end else if (direct_active) begin
            case (tx_index)
                0,1: tx_data = HEADER_BYTE;
                2: tx_data = direct_id;
                3: tx_data = length_field;
                4: tx_data = direct_read ? INST_READ : direct_size == 0 ? INST_PING : INST_WRITE;
                5: tx_data = direct_addr;
                6: tx_data = direct_read ? 8'd2 : direct_data[7:0];
                7: tx_data = direct_data[15:8];
                8: tx_data = direct_data[23:16];
                9: tx_data = direct_data[31:24];
                default: tx_data = 0;
            endcase
        end else begin
            case (tx_index)
                5'd0, 5'd1: tx_data = HEADER_BYTE;
                5'd2:       tx_data = sending_ping ? ping_id : BROADCAST_ID;
                5'd3:       tx_data = length_field;
                5'd4:       tx_data = sending_ping ? INST_PING : INST_SYNC_WRITE;
                5'd5:       tx_data = torque_write ? ADDR_TORQUE_ENABLE : ADDR_GOAL_POSITION;
                5'd6:       tx_data = torque_write ? 8'd1 : 8'd4;
                5'd7:       tx_data = pair_first;
                5'd8:       tx_data = torque_write ? 8'd1 : goal_position[7:0];
                5'd9:       tx_data = torque_write ? pair_second : goal_position[15:8];
                5'd10:      tx_data = torque_write ? 8'd1 : speed_limit[7:0];
                5'd11:      tx_data = speed_limit[15:8];
                5'd12:      tx_data = pair_second;
                5'd13:      tx_data = goal_position[7:0];
                5'd14:      tx_data = goal_position[15:8];
                5'd15:      tx_data = speed_limit[7:0];
                5'd16:      tx_data = speed_limit[15:8];
                default:    tx_data = 8'd0;
            endcase
        end
    end

    always_ff @(posedge CLOCK_50) begin
        if (!rst_n) begin
            command         <= INIT_POSITION;
            tx_state        <= WAIT_SLOT;
            delay_remaining <= STEP_LAST;
            tx_index        <= 5'd0;
            tx_sum          <= 8'd0;
            sending_ping    <= 1'b0;
            ping_gap_remaining <= '0;
            ping_id         <= 0;
            ping_second     <= 0;
            direct_active   <= 0;
            last_was_pair   <= 0;
            reply_timer     <= 0;
            sample_index    <= 5'd0;
        end else begin
            // Time slots are measured between packet starts, including time on the wire.
            if (delay_remaining != 0)
                delay_remaining <= delay_remaining - 1'b1;

            case (tx_state)
                WAIT_SLOT: if (pair_due) begin
                    last_was_pair <= 1;
                    tx_index        <= 5'd0;
                    case (command)
                        INIT_POSITION: delay_remaining <= INIT_GAP_LAST;
                        INIT_TORQUE:   delay_remaining <= HOME_LAST;
                        default:       delay_remaining <= SAMPLE_LAST;
                    endcase
                    tx_state        <= SEND;
                end else if (direct_accept) begin
                    last_was_pair <= 0;
                    direct_active <= 1;
                    tx_index <= 0;
                    tx_state <= SEND;
                end

                SEND: if (tx_ready) begin
                    if (tx_index == 0)
                        tx_sum <= 8'd0;
                    else if (tx_index >= 5'd2)
                        tx_sum <= tx_sum + tx_data;
                    if (tx_index == checksum_index)
                        tx_state <= DRAIN;
                    else
                        tx_index <= tx_index + 1'b1;
                end

                DRAIN: if (!DXL_TX_EN) begin
                    if (direct_active) begin
                        reply_timer <= 16'd49999; // 1 ms covers return delay and status frame.
                        tx_state <= REPLY_WINDOW;
                    end else if (!sending_ping) begin
                        // Allow 100 us after the Sync Write stop bit before the next instruction.
                        ping_gap_remaining <= 13'd4999;
                        sending_ping <= 1'b1;
                        ping_id      <= ping_second ? pair_second : pair_first;
                        ping_second  <= !ping_second;
                        tx_index     <= 5'd0;
                        tx_state     <= PING_GAP;
                    end else begin
                        sending_ping <= 1'b0;
                        if (command == INIT_POSITION)
                            command <= INIT_TORQUE;
                        else if (command == INIT_TORQUE)
                            command <= CENTER_TO_POS;
                        else begin
                            sample_index <= sample_index + 1'b1; // Wrap after 32 samples.
                            if (sample_index == 5'd31) begin
                                case (command)
                                    CENTER_TO_POS, NEG_TO_POS: command <= POS_TO_CENTER;
                                    POS_TO_CENTER:             command <= CENTER_TO_NEG;
                                    CENTER_TO_NEG:             command <= NEG_TO_POS;
                                    default:                   command <= INIT_POSITION;
                                endcase
                            end
                        end
                        reply_timer <= 16'd49999;
                        tx_state <= REPLY_WINDOW;
                    end
                end

                PING_GAP: begin
                    if (ping_gap_remaining == 0)
                        tx_state <= SEND;
                    else
                        ping_gap_remaining <= ping_gap_remaining - 1'b1;
                end

                REPLY_WINDOW: if (reply_timer == 0) begin
                    direct_active <= 0;
                    tx_state <= WAIT_SLOT;
                end else reply_timer <= reply_timer - 1'b1;

                default: tx_state <= WAIT_SLOT;
            endcase
        end
    end

    wire [7:0] rx_data;
    wire rx_valid, rx_frame_error;
    dxl_uart_half_duplex uart (
        .clk(CLOCK_50), .rst_n(rst_n),
        .tx_valid(tx_state == SEND), .tx_data(tx_data),
        .tx_last(tx_index == checksum_index), .tx_ready(tx_ready),
        .rx_data(rx_data), .rx_valid(rx_valid), .rx_frame_error(rx_frame_error),
        .uart_tx(DXL_TX), .uart_rx(DXL_RX), .tx_en(DXL_TX_EN)
    );

    // READ returns two little-endian data bytes. PING/WRITE return status only.
    logic [2:0] rx_index;
    ax12a_byte_t status_error;
    logic [15:0] rx_word;
    logic [7:0] rx_length;
    logic [1:0] status_seen;
    logic status_fault, direct_seen;
    wire [7:0] expected_id = direct_active ? direct_id : ping_id;
    assign LEDR = {status_fault, pair_enable ? (&status_seen) : direct_seen, DXL_TX_EN};

    always_ff @(posedge CLOCK_50) begin
        if (!rst_n) begin
            rx_index     <= 3'd0;
            status_error <= 8'd0;
            status_seen  <= 2'b00;
            status_fault <= 1'b0;
            direct_reply <= 0;
            direct_error <= 0;
            direct_seen <= 0;
            direct_word <= 0;
            rx_word <= 0;
            rx_length <= MIN_LENGTH;
        end else if (direct_accept) begin
            direct_reply <= 0;
            direct_error <= 0;
            direct_word <= 0;
            rx_index <= 0;
        end else if (DXL_TX_EN || tx_state != REPLY_WINDOW) begin
            rx_index <= 3'd0;
        end else if (rx_frame_error) begin
            rx_index     <= 3'd0;
            status_fault <= 1'b1;
        end else if (rx_valid && !(direct_active && direct_reply)) begin
            case (rx_index)
                3'(HEADER_1_INDEX), 3'(HEADER_2_INDEX):
                    rx_index <= (rx_data == HEADER_BYTE) ? rx_index + 1'b1 : 3'd0;
                3'(ID_INDEX): begin
                    // Stay synchronized if there are more than two header bytes.
                    if (rx_data == expected_id)
                        rx_index <= 3'(LENGTH_INDEX);
                    else if (rx_data != HEADER_BYTE)
                        rx_index <= 3'd0;
                end
                3'(LENGTH_INDEX): begin
                    rx_length <= rx_data;
                    rx_index <= (rx_data == MIN_LENGTH || (read_word && rx_data == 4)) ?
                                3'(INST_ERROR_INDEX) : 3'd0;
                end
                3'(INST_ERROR_INDEX): begin
                    status_error <= rx_data;
                    rx_word <= 0;
                    // A parameterless READ error is valid, a plain success ACK is not.
                    if (read_word && rx_length == MIN_LENGTH && rx_data == 0) rx_index <= 0;
                    else rx_index <= rx_length == MIN_LENGTH ? 3'd7 : 3'd5;
                end
                3'd5: begin rx_word[7:0] <= rx_data; rx_index <= 6; end
                3'd6: begin rx_word[15:8] <= rx_data; rx_index <= 7; end
                3'd7: begin
                    rx_index <= 3'd0;
                    if (rx_data == packet_checksum(expected_id, rx_length, status_error,
                                                   rx_word[7:0] + rx_word[15:8])) begin
                        if (direct_active) begin
                            direct_reply <= 1;
                            direct_error <= status_error;
                            direct_word <= rx_word;
                            direct_seen <= 1;
                        end else if (pair_enable && tx_state == REPLY_WINDOW)
                            status_seen[ping_id == pair_second] <= 1'b1;
                        status_fault <= status_fault | (status_error != 8'd0);
                    end else begin
                        status_fault <= 1'b1;
                    end
                end
                default: rx_index <= 3'd0;
            endcase
        end
    end
endmodule
