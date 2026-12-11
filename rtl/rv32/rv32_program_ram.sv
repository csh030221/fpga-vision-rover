// Both ports share the same image. JTAG takes the data port while SW17 holds the CPU.
module rv32_program_ram #(parameter ADDR_BITS=11)(input wire clk, hold, input wire [ADDR_BITS-1:0] addr,
                        input wire fetch_en, input wire [ADDR_BITS-1:0] fetch_addr, output logic [31:0] fetch_word,
                        input wire [3:0] we, input wire [31:0] wd, output logic [31:0] q);
    wire [ADDR_BITS+33:0] source;
    wire [33:0] probe;
`ifdef DE2_JTAG_RAM
    altsource_probe #(.instance_id("RV32"), .source_width(ADDR_BITS+34), .probe_width(34),
                      .enable_metastability("YES"), .source_initial_value("0")) link (
        .source_clk(clk), .source_ena(1'b1), .source(source), .probe(probe)
    );
`else
    assign source = '0; // Testbench drives the same command port as the JTAG host.
`endif
    logic request = 0, ack = 0;
    logic [1:0] phase = 0;
    logic [31:0] reply = 0;
    // Payload stays stable until ack. Delay the request another cycle after synchronization.
    always_ff @(posedge clk) request <= source[ADDR_BITS+33];
    wire accept = hold && phase == 0 && request != ack;
    wire [ADDR_BITS-1:0] index = hold ? source[ADDR_BITS+31:32] : addr;
    wire [3:0] enables = hold ? {4{accept && source[ADDR_BITS+32]}} : we;
    wire [31:0] data = hold ? source[31:0] : wd;
`ifdef FPGA_BOOT
    // Both M4K read copies share all byte-enabled writes and initial contents.
    wire [31:0] read_word[0:1];
    genvar copy;
    generate for (copy=0; copy<2; copy=copy+1) begin : memory_copy
        altsyncram #(
            .operation_mode("DUAL_PORT"), .intended_device_family("Cyclone II"),
            .width_a(32), .widthad_a(ADDR_BITS), .numwords_a(1<<ADDR_BITS), .width_byteena_a(4),
            .width_b(32), .widthad_b(ADDR_BITS), .numwords_b(1<<ADDR_BITS),
            .address_reg_b("CLOCK0"), .outdata_reg_b("UNREGISTERED"),
            .read_during_write_mode_mixed_ports("OLD_DATA"),
            .init_file("../build/firmware.mif")
        ) memory (
            .clock0(clk), .address_a(index), .data_a(data),
            .wren_a(|enables), .byteena_a(enables),
            .address_b(copy==0 ? fetch_addr : index),
            .addressstall_b(copy==0 ? !fetch_en : 1'b0),
            .q_b(read_word[copy])
        );
    end endgenerate
    assign fetch_word=read_word[0];
    assign q=read_word[1];
`else
    logic [31:0] ram[0:(1<<ADDR_BITS)-1];
    initial $readmemh("build/firmware.hex", ram);
    always_ff @(posedge clk)
        if (fetch_en) fetch_word <= ram[fetch_addr];
    always_ff @(posedge clk) begin
        q <= ram[index];
        for (int i=0;i<4;i=i+1)
            if (enables[i]) ram[index][i*8+:8] <= data[i*8+:8];
    end
`endif
    always_ff @(posedge clk) begin
        if (!hold) begin
            ack <= request;
            phase <= 0;
        end else case (phase)
            0: if (accept) phase <= 1;
            1: phase <= 2; // Synchronous read after potential write.
            default: begin reply <= q; ack <= request; phase <= 0; end
        endcase
    end
    assign probe = {hold, ack, reply};
endmodule
