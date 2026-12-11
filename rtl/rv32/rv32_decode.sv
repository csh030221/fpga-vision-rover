package rv32_control;
    typedef enum logic [3:0] {BAD, ALU_R, ALU_I, LOAD, STORE, BRANCH,
                              JAL, JALR, LUI, AUIPC, FENCE} op_t;
endpackage

module rv32_decode(input wire [31:0] insn, output rv32_control::op_t op,
                   output logic [31:0] imm);
    import rv32_control::*;
    wire [2:0] f3 = insn[14:12];
    wire [6:0] f7 = insn[31:25];
    always_comb begin
        op = BAD;
        imm = {{20{insn[31]}},insn[31:20]}; // I format
        case (insn[6:0])
            7'h33: if (f7 == 0 || (f7 == 7'h20 && (f3 == 0 || f3 == 5))) op = ALU_R;
            7'h13: if ((f3 != 1 && f3 != 5) || f7 == 0 || (f3 == 5 && f7 == 7'h20)) op = ALU_I;
            7'h03: if (f3 == 0 || f3 == 1 || f3 == 2 || f3 == 4 || f3 == 5) op = LOAD;
            7'h23: begin
                if (f3 <= 2) op = STORE;
                imm = {{20{insn[31]}},insn[31:25],insn[11:7]};
            end
            7'h63: begin
                if (f3 != 2 && f3 != 3) op = BRANCH;
                imm = {{19{insn[31]}},insn[31],insn[7],insn[30:25],insn[11:8],1'b0};
            end
            7'h6f: begin
                op = JAL;
                imm = {{11{insn[31]}},insn[31],insn[19:12],insn[20],insn[30:21],1'b0};
            end
            7'h67: if (f3 == 0) op = JALR;
            7'h37, 7'h17: begin
                if (insn[6:0] == 7'h37) op = LUI;
                else op = AUIPC;
                imm = {insn[31:12],12'b0};
            end
            7'h0f: if (f3 == 0) op = FENCE;
            default: ;
        endcase
    end
endmodule
