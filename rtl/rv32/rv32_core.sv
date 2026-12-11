// Five in-order stages, with a RAW interlock and WB-to-ID bypass.
// The synchronous instruction RAM output register holds the IF/ID instruction.
module rv32_core #(parameter RAM_ADDR_BITS=11)(input wire clk, resetn, output logic trap,
                 output logic [31:0] fetch_pc, output wire fetch_en, input wire [31:0] fetch_word,
                 output wire valid, input wire ready, output wire [31:0] addr, wdata,
                 output wire [3:0] wstrb, input wire [31:0] rdata);
    import rv32_control::*;

    logic ifid_valid, idex_valid, exmem_valid, memwb_valid;
    logic [31:0] ifid_pc, idex_pc, idex_a, idex_b, idex_imm;
    op_t idex_op;
    logic [2:0] idex_f3, exmem_f3;
    logic idex_bit30, exmem_load, exmem_store;
    logic [4:0] idex_rd, exmem_rd, memwb_rd;
    logic [31:0] exmem_result, exmem_store_data, memwb_value;

    // ID. An instruction fetch outside the program RAM is illegal.
    op_t id_op;
    wire [31:0] id_imm, rf_a, rf_b;
    wire [4:0] rs1 = fetch_word[19:15], rs2 = fetch_word[24:20];
    rv32_decode decoder(fetch_word, id_op, id_imm);
    wire uses_a = id_op == ALU_R || id_op == ALU_I || id_op == LOAD ||
                  id_op == STORE || id_op == BRANCH || id_op == JALR;
    wire uses_b = id_op == ALU_R || id_op == STORE || id_op == BRANCH;
    wire writes_rd = id_op != STORE && id_op != BRANCH && id_op != FENCE && id_op != BAD;
    wire wb_write = resetn && memwb_valid && memwb_rd != 0;
    rv32_regfile regfile(clk, wb_write, rs1, rs2, memwb_rd, memwb_value, rf_a, rf_b);

    wire pending_ex = idex_valid && idex_rd != 0;
    wire pending_mem = exmem_valid && exmem_rd != 0;
    wire stall_a = uses_a && ((pending_ex && idex_rd == rs1) || (pending_mem && exmem_rd == rs1));
    wire stall_b = uses_b && ((pending_ex && idex_rd == rs2) || (pending_mem && exmem_rd == rs2));
    wire raw_stall = ifid_valid && (stall_a || stall_b);

    // EX. All control transfers resolve here, before a younger instruction can issue a store.
    wire [31:0] alu_result;
    wire branch_taken;
    rv32_alu alu(idex_f3, idex_op == rv32_control::ALU_R && idex_bit30, idex_bit30,
                 idex_a, idex_op == rv32_control::ALU_I ? idex_imm : idex_b, alu_result, branch_taken);
    wire [31:0] effective = idex_a + idex_imm;
    wire [31:0] pc_relative = idex_pc + idex_imm;
    wire [31:0] target = idex_op == JALR ? {effective[31:1],1'b0} : pc_relative;
    wire redirect = idex_valid && (idex_op == JAL || idex_op == JALR ||
                                   (idex_op == BRANCH && branch_taken));
    wire ex_load = idex_op == LOAD, ex_store = idex_op == STORE;
    wire bad_align = (idex_f3[1:0] == 1 && effective[0]) ||
                     (idex_f3[1:0] == 2 && |effective[1:0]);
    wire ex_fault = idex_valid && (idex_op == BAD || (redirect && |target[1:0]) ||
                                    ((ex_load || ex_store) && bad_align));

    logic [31:0] ex_result;
    always_comb begin
        case (idex_op)
            LOAD, STORE: ex_result = effective;
            LUI:        ex_result = idex_imm;
            AUIPC:      ex_result = pc_relative;
            JAL, JALR:  ex_result = idex_pc + 32'd4;
            default:    ex_result = alu_result;
        endcase
    end

    // MEM. One request remains stable until the single acknowledgement, including MMIO.
    assign valid = resetn && exmem_valid && (exmem_load || exmem_store);
    wire mem_wait = valid && !ready;
    assign addr = {exmem_result[31:2],2'b00};
    wire [4:0] shift = {exmem_result[1:0],3'b000};
    wire [3:0] lanes = exmem_f3 == 0 ? 4'b0001 : exmem_f3 == 1 ? 4'b0011 : 4'b1111;
    assign wstrb = valid && exmem_store ? lanes << exmem_result[1:0] : 4'd0;
    assign wdata = exmem_store_data << shift;
    wire [31:0] loaded = rdata >> shift;
    logic [31:0] load_result;
    always_comb begin
        case (exmem_f3)
            0: load_result = {{24{loaded[7]}},loaded[7:0]};
            1: load_result = {{16{loaded[15]}},loaded[15:0]};
            4: load_result = {24'd0,loaded[7:0]};
            5: load_result = {16'd0,loaded[15:0]};
            default: load_result = rdata;
        endcase
    end

    assign fetch_en = resetn && !trap && !mem_wait && !raw_stall;

    always_ff @(posedge clk) begin
        if (!resetn) begin
            fetch_pc <= 0;
            trap <= 0;
            ifid_valid <= 0;
            idex_valid <= 0;
            exmem_valid <= 0;
            memwb_valid <= 0;
        end else begin
            // WB drains even when MEM is waiting. A held request retires exactly once.
            memwb_valid <= exmem_valid && !mem_wait;
            memwb_rd <= exmem_rd;
            memwb_value <= exmem_load ? load_result : exmem_result;
            if (!mem_wait) begin
                exmem_valid <= idex_valid && !ex_fault;
                exmem_rd <= idex_rd;
                exmem_load <= ex_load;
                exmem_store <= ex_store;
                exmem_f3 <= idex_f3;
                exmem_result <= ex_result;
                exmem_store_data <= idex_b;

                if (trap || ex_fault || redirect) begin
                    ifid_valid <= 0;
                    idex_valid <= 0;
                    if (ex_fault) trap <= 1;
                    if (redirect) fetch_pc <= target;
                end else if (raw_stall) begin
                    idex_valid <= 0; // Hold IF/ID and inject one bubble into EX.
                end else begin
                    ifid_pc <= fetch_pc;
                    fetch_pc <= fetch_pc + 32'd4;
                    ifid_valid <= 1;
                    idex_valid <= ifid_valid;
                    idex_pc <= ifid_pc;
                    if (|ifid_pc[31:RAM_ADDR_BITS+2]) idex_op <= BAD;
                    else idex_op <= id_op;
                    idex_f3 <= fetch_word[14:12];
                    idex_bit30 <= fetch_word[30];
                    idex_imm <= id_imm;
                    idex_rd <= writes_rd ? fetch_word[11:7] : 5'd0;
                    idex_a <= wb_write && memwb_rd == rs1 ? memwb_value : rf_a;
                    idex_b <= wb_write && memwb_rd == rs2 ? memwb_value : rf_b;
                end
            end
        end
    end
endmodule
