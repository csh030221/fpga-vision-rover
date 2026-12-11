module rv32_alu(input wire [2:0] funct3, input wire subtract, arithmetic_shift,
                input wire [31:0] a,b, output logic [31:0] result,
                output logic take_branch);
    wire signed_less = $signed(a) < $signed(b);
    wire unsigned_less = a < b;
    always_comb begin
        case (funct3)
            0: result = subtract ? a-b : a+b;
            1: result = a << b[4:0];
            2: result = {31'd0,signed_less};
            3: result = {31'd0,unsigned_less};
            4: result = a ^ b;
            5: if (arithmetic_shift) result = $signed(a) >>> b[4:0];
               else result = a >> b[4:0];
            6: result = a | b;
            7: result = a & b;
        endcase
        case (funct3)
            0: take_branch = a == b;
            1: take_branch = a != b;
            4: take_branch = signed_less;
            5: take_branch = !signed_less;
            6: take_branch = unsigned_less;
            7: take_branch = !unsigned_less;
            default: take_branch = 0;
        endcase
    end
endmodule
