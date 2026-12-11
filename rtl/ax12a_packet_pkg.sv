// ROBOTIS e-Manual: DYNAMIXEL Protocol 1.0 and AX-12A Control Table.
// https://emanual.robotis.com/docs/en/dxl/protocol1/
// https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/
package ax12a_packet_pkg;
    typedef logic [7:0] ax12a_byte_t;

    // Wire order: FF FF ID LENGTH (INSTRUCTION or ERROR) PARAMS... CHECKSUM.
    localparam ax12a_byte_t HEADER_BYTE   = 8'hFF;
    localparam ax12a_byte_t BROADCAST_ID  = 8'hFE;
    localparam ax12a_byte_t MAX_DEVICE_ID = 8'hFD;

    localparam int HEADER_1_INDEX    = 0;
    localparam int HEADER_2_INDEX    = 1;
    localparam int ID_INDEX          = 2;
    localparam int LENGTH_INDEX      = 3;
    localparam int INST_ERROR_INDEX  = 4;
    localparam int PARAM_START_INDEX = 5; // Checksum index is this plus parameter count.
    localparam int MIN_PACKET_BYTES  = 6;
    localparam ax12a_byte_t MIN_LENGTH = 8'd2; // INSTRUCTION or ERROR, plus CHECKSUM.

    localparam ax12a_byte_t INST_PING          = 8'h01;
    localparam ax12a_byte_t INST_READ          = 8'h02; // Address, byte count.
    localparam ax12a_byte_t INST_WRITE         = 8'h03; // Address, data bytes.
    localparam ax12a_byte_t INST_REG_WRITE     = 8'h04; // Same parameters as WRITE.
    localparam ax12a_byte_t INST_ACTION        = 8'h05;
    localparam ax12a_byte_t INST_FACTORY_RESET = 8'h06;
    // Broadcast ID. Parameters: address, bytes per device, then (ID, data...) per device.
    localparam ax12a_byte_t INST_SYNC_WRITE    = 8'h83;

    // Status packet ERROR byte masks. Multiple error bits may be set together.
    localparam ax12a_byte_t ERR_INPUT_VOLTAGE = 8'h01;
    localparam ax12a_byte_t ERR_ANGLE_LIMIT   = 8'h02;
    localparam ax12a_byte_t ERR_OVERHEATING   = 8'h04;
    localparam ax12a_byte_t ERR_RANGE         = 8'h08;
    localparam ax12a_byte_t ERR_CHECKSUM      = 8'h10;
    localparam ax12a_byte_t ERR_OVERLOAD      = 8'h20;
    localparam ax12a_byte_t ERR_INSTRUCTION   = 8'h40;

    // AX-12A control table start addresses. Two-byte values use low byte first.
    // EEPROM                                                  Size, access
    localparam ax12a_byte_t ADDR_MODEL_NUMBER        = 8'd0;  // 2, R
    localparam ax12a_byte_t ADDR_FIRMWARE_VERSION    = 8'd2;  // 1, R
    localparam ax12a_byte_t ADDR_ID                  = 8'd3;  // 1, RW
    localparam ax12a_byte_t ADDR_BAUD_RATE           = 8'd4;  // 1, RW
    localparam ax12a_byte_t ADDR_RETURN_DELAY_TIME   = 8'd5;  // 1, RW
    localparam ax12a_byte_t ADDR_CW_ANGLE_LIMIT      = 8'd6;  // 2, RW
    localparam ax12a_byte_t ADDR_CCW_ANGLE_LIMIT     = 8'd8;  // 2, RW
    localparam ax12a_byte_t ADDR_TEMPERATURE_LIMIT   = 8'd11; // 1, RW
    localparam ax12a_byte_t ADDR_MIN_VOLTAGE_LIMIT   = 8'd12; // 1, RW
    localparam ax12a_byte_t ADDR_MAX_VOLTAGE_LIMIT   = 8'd13; // 1, RW
    localparam ax12a_byte_t ADDR_MAX_TORQUE          = 8'd14; // 2, RW
    localparam ax12a_byte_t ADDR_STATUS_RETURN_LEVEL = 8'd16; // 1, RW
    localparam ax12a_byte_t ADDR_ALARM_LED           = 8'd17; // 1, RW
    localparam ax12a_byte_t ADDR_SHUTDOWN            = 8'd18; // 1, RW

    // RAM                                                      Size, access
    localparam ax12a_byte_t ADDR_TORQUE_ENABLE         = 8'd24; // 1, RW
    localparam ax12a_byte_t ADDR_LED                   = 8'd25; // 1, RW
    localparam ax12a_byte_t ADDR_CW_COMPLIANCE_MARGIN  = 8'd26; // 1, RW
    localparam ax12a_byte_t ADDR_CCW_COMPLIANCE_MARGIN = 8'd27; // 1, RW
    localparam ax12a_byte_t ADDR_CW_COMPLIANCE_SLOPE   = 8'd28; // 1, RW
    localparam ax12a_byte_t ADDR_CCW_COMPLIANCE_SLOPE  = 8'd29; // 1, RW
    localparam ax12a_byte_t ADDR_GOAL_POSITION         = 8'd30; // 2, RW
    localparam ax12a_byte_t ADDR_MOVING_SPEED          = 8'd32; // 2, RW
    localparam ax12a_byte_t ADDR_TORQUE_LIMIT          = 8'd34; // 2, RW
    localparam ax12a_byte_t ADDR_PRESENT_POSITION      = 8'd36; // 2, R
    localparam ax12a_byte_t ADDR_PRESENT_SPEED         = 8'd38; // 2, R
    localparam ax12a_byte_t ADDR_PRESENT_LOAD          = 8'd40; // 2, R
    localparam ax12a_byte_t ADDR_PRESENT_VOLTAGE       = 8'd42; // 1, R
    localparam ax12a_byte_t ADDR_PRESENT_TEMPERATURE   = 8'd43; // 1, R
    localparam ax12a_byte_t ADDR_REGISTERED            = 8'd44; // 1, R
    localparam ax12a_byte_t ADDR_MOVING                = 8'd46; // 1, R
    localparam ax12a_byte_t ADDR_LOCK                  = 8'd47; // 1, RW
    localparam ax12a_byte_t ADDR_PUNCH                 = 8'd48; // 2, RW

    // Status Return Level register values for unicast requests.
    localparam ax12a_byte_t RETURN_PING_ONLY = 8'd0;
    localparam ax12a_byte_t RETURN_PING_READ = 8'd1;
    localparam ax12a_byte_t RETURN_ALL       = 8'd2;

    // The 8-bit LENGTH field can represent up to 253 parameter bytes.
    function automatic ax12a_byte_t packet_length(input ax12a_byte_t param_count);
        return param_count + MIN_LENGTH;
    endfunction

    // param_sum is the low byte of the sum of all parameters, or zero if absent.
    // The two header bytes are excluded from the checksum.
    function automatic ax12a_byte_t packet_checksum(
        input ax12a_byte_t id,
        input ax12a_byte_t length,
        input ax12a_byte_t instruction_or_error,
        input ax12a_byte_t param_sum
    );
        return ~(id + length + instruction_or_error + param_sum);
    endfunction
endpackage
