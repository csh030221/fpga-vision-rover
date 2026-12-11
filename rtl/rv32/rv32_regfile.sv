module rv32_regfile(input wire clk, we, input wire [4:0] rs1, rs2, rd,
                    input wire [31:0] wd, output wire [31:0] a,b);
    logic [31:0] regs[1:31];
    always_ff @(posedge clk)
        if (we && rd != 0) regs[rd] <= wd;
    assign a = rs1 == 0 ? 32'd0 : regs[rs1];
    assign b = rs2 == 0 ? 32'd0 : regs[rs2];
endmodule
