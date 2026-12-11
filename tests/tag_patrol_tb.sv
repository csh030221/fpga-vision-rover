`ifndef TAG_PATROL_TB
`define TAG_PATROL_TB
`timescale 1ns/1ns
// Run the integrated word HEX on the FPGA core with a tag camera and AX feedback.
module tag_patrol_tb;
    localparam CB=64, ZB=12;
    reg clk=0, sw=1, cam=1, zig=1;
    always #10 clk=!clk;
    wire [5:0] led;
    de2_vision_soc #(.CAMERA_BIT_CYCLES(CB),.ZIG_BIT_CYCLES(ZB)) dut
        (.CLOCK_50(clk),.KEY(1'b1),.SW(sw),.LEDR(led),.CAM_RX(cam),.ZIG_RX(zig),.DXL_RX(1'b1));
    integer base=0, ms=0, divider=0, pings=0, cycles=0;
    wire [31:0] state_word=dut.program_ram.ram[base+1];
    integer pace=24;
    wire timed_drive = base && state_word >= 10 && state_word <= 14;
    // Leave enough time for two full three-box replies before the 300 ms
    // stale-frame watchdog when the simulated lens repeats a patrol frame.
    always @(posedge clk) if(++divider >= (timed_drive ? 160 : state_word==7 ? 500 : pace)) begin divider=0; ms++; end
    integer goals[0:15], wheel[1:4], torque[1:4], reads=0, deposits=0;
    reg [15:0] feedback=0;
    integer right_pivots=0, left_pivots=0, teach_id=1;
    wire overhead = cycles==1;
    integer drive_start=-1, peak=0, completed_drives[10:14];
    integer patrol_moves=0, forward_moves=0;
    integer approach_turns=0, center_turns=0;
    bit top_pitched;
    reg stop_requested=0;
    bit manual_ball, testing_jog;
    function automatic bit within_arm_limits(input int id, input int goal);
        case(id)
        8:  return goal inside {[31:558]};
        7:  return goal inside {[48:983]};
        6:  return goal inside {[0:713]};
        15: return goal inside {[0:1023]};
        9:  return goal inside {[494:613]};
        default: return 0;
        endcase
    endfunction
    always @(posedge clk) if(dut.io_write && dut.regno==6) begin
        integer id,addr; id=dut.wdata[7:0]; addr=dut.wdata[15:8];
        if(id>4 && addr==0) pings++;
        if(id<=4 && addr==24) begin
            torque[id]=dut.payload;
            if(timed_drive && id==4 && dut.payload==1) begin drive_start=ms; peak=0; end
            if(stop_requested && id==4 && dut.payload==0) drive_start=-1;
        end
        if(id<=4 && addr==32) begin
            wheel[id]=dut.payload;
            if(id==4 && timed_drive && drive_start>=0) begin
                int magnitude, duration, limit;
                magnitude=dut.payload & 1023;
                if(magnitude>peak) peak=magnitude;
                duration=state_word==12 ? (overhead ? 4700 : 2300) : 5000;
                limit=state_word<=11 ? 461 : 150;
                if(!magnitude && !stop_requested) begin
                    if(peak!=limit || ms-drive_start<duration-10 || ms-drive_start>duration+30)
                        $fatal(1,"stage %0d duration %0d peak %0d",state_word,ms-drive_start,peak);
                    completed_drives[state_word]++;
                    drive_start=-1;
                end
            end
            if(id==4 && dut.payload!=0) begin
                if((state_word==10 || state_word==13) &&
                   (goals[8]!=50 || goals[7]!=974 || goals[6]!=485 || goals[15]!=819 ||
                    goals[9]!=(overhead ? 566 : 579)))
                    $fatal(1,"load not secured in tucked pose");
                if((state_word==14 || state_word==11) &&
                   (goals[8]!=103 || goals[7]!=921 || goals[6]!=512 || goals[15]!=512 || goals[9]!=512))
                    $fatal(1,"arm not folded before backing out");
                case(state_word)
                7: begin if(dut.payload>150 || wheel[1]!=1024+wheel[2]) $fatal(1,"patrol outputs"); patrol_moves++; end
                3: begin
                    if(dut.program_ram.ram[base+9]==160) begin
                        if(!overhead || dut.payload>110 || wheel[1]!=wheel[2])
                            $fatal(1,"unexpected optical-center correction");
                        center_turns++;
                    end
                    if(dut.payload<1024 && wheel[1]>1024) forward_moves++;
                    if(dut.payload<1024 && wheel[1]<1024) approach_turns++;
                end
                10: begin
                    if(overhead && !top_pitched) $fatal(1,"missing raised wrist rotation");
                    if(dut.payload>461 || wheel[1]!=wheel[2] || completed_drives[12]!=deposits+1 ||
                       completed_drives[10]!=deposits)
                        $fatal(1,"loaded right pivot direction or pose");
                    right_pivots++;
                end
                11: begin
                    if(dut.payload<=1024 || dut.payload>1024+461 || wheel[1]!=wheel[2] ||
                       completed_drives[14]!=deposits || completed_drives[11]+1!=deposits)
                        $fatal(1,"empty left pivot direction or pose");
                    left_pivots++;
                end
                12: begin
                    if(dut.payload>150 || wheel[1]!=1024+wheel[2] || goals[8]!=(overhead ? 173 : 206) ||
                       goals[7]!=(overhead ? 836 : 975) || goals[6]!=(overhead ? 441 : 355) ||
                       goals[15]!=512 || goals[9]!=613)
                        $fatal(1,"unexpected pre-grasp creep");
                end
                13: begin
                    if(dut.payload>150 || wheel[1]!=1024+wheel[2] || completed_drives[10]!=deposits+1)
                        $fatal(1,"loaded approach to drop site");
                end
                14: begin
                    if(dut.payload<=1024 || dut.payload>1174 || wheel[2]!=1024+wheel[1] ||
                       completed_drives[13]!=deposits || completed_drives[14]+1!=deposits)
                        $fatal(1,"reverse after release");
                end
                default: $fatal(1,"unexpected track motion state %d",state_word);
                endcase
            end
        end
        if(id>4 && addr==30) begin
            if(torque[1] || torque[2] || torque[3] || torque[4]) $fatal(1,"arm moved with powered tracks");
            if(!within_arm_limits(id, dut.payload[15:0])) $fatal(1,"arm ID %0d goal %0d outside EEPROM limits",id,dut.payload[15:0]);
            if(state_word==6 && completed_drives[12]==cycles && id!=9 && goals[9]!=613 && !stop_requested)
                $fatal(1,"arm moved before full opening");
            if(overhead && state_word==6 && completed_drives[12]==2 && !top_pitched) begin
                if(id==8 || id==7 || goals[8]!=173 || goals[7]!=836 || (id==6 && goals[15]!=819))
                    $fatal(1,"wrist must finish pitching above the can before lowering");
                if(id==6 && dut.payload[15:0]==699) top_pitched=1;
            end
            if(id==9 && dut.payload[15:0]==613 && goals[15]==512 && goals[8]==332 && goals[7]==918 && goals[6]==286 && goals[9]==612) deposits++;
            if(id==9 && dut.payload[15:0]==613 && goals[15]==819 && goals[8]==300 && goals[7]==825 && goals[6]==699 && goals[9]==612) deposits++;
            goals[id]=dut.payload[15:0];
        end
        if(id>4 && (addr==6 || addr==8) && !dut.wdata[19]) $fatal(1,"arm EEPROM write");
        if(id>4 && dut.wdata[19]) begin
            if(addr==36) feedback=goals[id];
            if(id==9 && addr==40) begin
                feedback=testing_jog ? 0 : manual_ball ? (goals[id]<=520 ? 110 : 0) :
                         overhead ? (goals[id]<=566 ? 120 : goals[id]<=567 ? 119 : 0) :
                         goals[id]<=579 ? 130 : goals[id]<=580 ? 129 : 0;
                if(feedback) reads++;
            end
        end
    end
    task automatic zbyte(input byte b);
        zig=0; #(ZB*20); for(int i=0;i<8;i++)begin zig=b[i]; #(ZB*20);end zig=1; #(ZB*20);
    endtask
    task automatic remote(input integer key);
        zbyte(255);zbyte(85);zbyte(key);zbyte(~key);zbyte(key>>8);zbyte(~(key>>8));
    endtask
    task automatic cam_byte(input byte b);
        cam=0; #(CB*20); for(int i=0;i<8;i++)begin cam=b[i]; #(CB*20);end cam=1; #(CB*20);
    endtask
    task automatic frame(input byte op,input int len,input reg[79:0] payload);
        byte sum; sum=16+len+op;
        cam_byte(85);cam_byte(170);cam_byte(17);cam_byte(len);cam_byte(op);
        for(int i=0;i<len;i++)begin cam_byte(payload[i*8+:8]); sum+=payload[i*8+:8]; end
        cam_byte(sum);
    endtask

    reg [7:0] data[0:7];
    integer txlen=0, learned=0, seq=0, search=0, follow=0, rounds=0;
    event request;
    always @(posedge clk) if(dut.io_write && dut.regno==1) begin
        data[txlen]=dut.wdata; txlen++;
        if(txlen==data[3]+6) begin txlen=0; ->request; end
    end
    initial forever begin : camera
        integer sum, count, marker, x, width, frame_id;
        @request;
        sum=0; for(integer i=0;i<data[3]+5;i++) sum+=data[i];
        if(data[5+data[3]]!=(sum&255)) $fatal(1,"checksum");
        #(CB*20*13);
        case(data[4])
        'h2d: begin
            if(data[5]!=5 || data[6]!=0) $fatal(1,"expected Tag Recognition");
            frame('h2e,0,0); search=0; follow=0;
        end
        'h36: begin
            if(learned>=3 || data[5]!=learned+1 || data[5]!=teach_id || data[6]!=0) $fatal(1,"registration");
            learned++; frame('h2e,0,0);
        end
        'h21: begin
            seq++;
            frame_id=seq;
            marker=(teach_id<=learned) ? teach_id : 0;
            if(rounds) marker=cycles ? 1 : 2;
            if(rounds && state_word==3 && follow>5) marker=3;
            count=1;
            x=marker==3 ? 174 : marker ? 138+8*marker : 160;
            width=70+5*marker;
            if(state_word==7) begin
                search++;
                if(cycles==0) begin
                    // 9 detections in the first 30 unique frames. Poll #12
                    // repeats the previous positive frame. Then 10 hits and
                    // 20 misses: qualify only after finishing that second set.
                    if(search==12) frame_id=seq-1;
                    count=(search>=3 && search<=12) || (search>=32 && search<=41);
                    if(search>61) $fatal(1,"missed 10/30 boundary");
                    if(search>=6 && !torque[4]) $fatal(1,"patrol stopped early on intermittent tags");
                    if(search==32) $display("PASS: 9/30 with duplicate poll and multiple boxes kept patrolling");
                end else if(cycles==1) begin
                    if(search>30 || torque[4]) $fatal(1,"initially visible tag patrol");
                end else begin
                    // Two different valid IDs over ten frames, ending with ID 1.
                    count=search%3==0;
                    if(search<=15) marker=2;
                    if(search>30) $fatal(1,"missed mixed-ID patrol window");
                end
            end
            if(state_word==3) begin
                if(rounds && follow==0) begin
                    if(search!=(cycles==0 ? 61 : 30) || torque[4] ||
                       dut.program_ram.ram[base+3]!=(cycles==0 ? 2 : 1))
                        $fatal(1,"patrol handoff: cycles=%d polls=%d",cycles,search);
                    $display("PASS: patrol handoff cycle=%0d polls=%0d ID=%0d",cycles,search,dut.program_ram.ram[base+3]);
                end
                follow++;
                if(rounds && follow<=28) x=210;
                if(rounds && follow<=70) width=48;
                if(marker==3 && dut.program_ram.ram[base+9]==160 && center_turns) x=160;
            end
            // A smaller box of another ID and a duplicate of the selected ID must
            // lose, regardless of the order or the distractor's horizontal error.
            if(count && marker && (rounds || seq%5==0)) count=3;
            frame('h29,10,{32'd0,frame_id[15:0],learned[15:0],count[15:0]});
            if(count==3) frame('h2a,10,{16'd1,16'd20,16'd20,16'd110,16'd220});
            if(count) frame('h2a,10,{marker[15:0],16'd50,width[15:0],
                rounds && seq%4==0 ? (overhead ? 16'd40 : 16'd230) : (overhead ? 16'd121 : 16'd120),x[15:0]});
            if(count==3) frame('h2a,10,{marker[15:0],16'd17,16'd17,16'd150,16'd70});
        end
        default: $fatal(1,"unexpected command %h",data[4]);
        endcase
    end
    always @(state_word) if(base && !$isunknown(state_word)) begin
        $display("tag stage=%0d frame=%0d deposits=%0d time=%0t",state_word,seq,deposits,$time);
        $fflush();
    end
    integer key=0, sent=-1;
    task automatic click(input integer mask);
        key=mask; wait(sent==mask); key=0; wait(sent==0);
    endtask
    task automatic test_jog(input int mask, input int id);
        int initial_goal, final_goal;
        initial_goal=goals[id];
        key=mask;
        wait(sent==mask && goals[id]!=initial_goal);
        if ((mask[0] && goals[id]<initial_goal) || (!mask[0] && goals[id]>initial_goal))
            $fatal(1,"incorrect direction for ID %0d",id);
        key=0; wait(sent==0);
        repeat(3000) @(negedge clk);
        final_goal=goals[id];
        repeat(40000) @(negedge clk);
        if(goals[id]!=final_goal) $fatal(1,"ID %0d moved after release",id);
    endtask
    initial forever begin : radio
        integer current;
        wait(!sw); current=key; remote(current); sent=current;
        repeat(1500) @(negedge clk);
    end
    // startup.S loads the exclusive BSS end into t1 before its first bgeu.
    integer bss_end=0, min_sp='h4000;
    always @(posedge clk) begin
        if (!bss_end && dut.cpu.idex_valid && dut.cpu.idex_pc==20)
            bss_end=dut.cpu.idex_b;
        if (bss_end && dut.cpu.regfile.regs[2]<min_sp) begin
            min_sp=dut.cpu.regfile.regs[2];
            if (min_sp<bss_end) $fatal(1,"stack collided with globals");
        end
    end
    final $display("Stack margin: %0d bytes, bss_end=%h min_sp=%h", min_sp-bss_end, bss_end, min_sp);
    always @(posedge clk) if (dut.cpu.ex_fault && !dut.cpu.mem_wait) begin
        $display("CPU fault PC=%h instruction=%h addr=%h target=%h sp=%h ra=%h",
                 dut.cpu.idex_pc, dut.program_ram.ram[dut.cpu.idex_pc[13:2]],
                 dut.cpu.effective, dut.cpu.target, dut.cpu.regfile.regs[2], dut.cpu.regfile.regs[1]);
        $fflush();
    end
    always @(posedge led[5]) $fatal(1,"CPU trap");
    always @(posedge clk) if(led[4:3]==3 && !stop_requested) $fatal(1,"fault state=%d reason=%d",state_word,dut.program_ram.ram[base+2]);
    initial begin
        manual_ball=$test$plusargs("manual_ball");
        force dut.millis=ms; force dut.accepted=1; force dut.completed=1; force dut.replied=1;
        force dut.motor_error=0; force dut.motor_word=feedback;
        #1; for(int i=0;i<4096;i++) if(dut.program_ram.ram[i]===32'h41555431) base=i;
        if(!base) $fatal(1,"missing HEX metadata");
        #300; sw=0; wait(pings==5); repeat(1800) @(negedge clk);
        click(64); wait(led[4:3]==1);
        if($test$plusargs("manual_arm")) begin
            int motor[5]='{8,7,6,15,9};
            pace=100;
            testing_jog=1;
            foreach(motor[j]) begin
                test_jog('h411+2*j,motor[j]);
                test_jog('h410+2*j,motor[j]);
            end
            test_jog('h411,8);
            click('h420); repeat(20000) @(negedge clk);
            if(state_word!=0 || led[4:3]!=1) $fatal(1,"preset accepted before returning to ready");
            click('h422); wait(goals[8]==103 && led[4:3]==1);
            testing_jog=0;
            pace=18;
            repeat(2) begin
                click('h420+cycles);
                wait(state_word==6); wait(state_word==11);
                wait(state_word==0 && led[4:3]==1);
                cycles++;
            end
            foreach(completed_drives[i]) if(completed_drives[i]!=2) $fatal(1,"stage %0d count",i);
            if(seq || patrol_moves || deposits!=2 || reads<6) $fatal(1,"manual presets");
            $display("PASS: five joints in both directions, release and home interlock, two camera-free grasps, ground drops and ready returns");
            $finish;
        end
        if(manual_ball) begin
            click(512);
            wait(goals[9]==580 && goals[15]==819 && goals[8]==331);
            wait(goals[9]==520 && goals[15]==819 && goals[8]==380 && goals[7]==745);
            wait(goals[9]==595 && goals[8]==201 && goals[7]==321);
            wait(goals[8]==314 && goals[7]==294 && goals[6]==184);
            if(reads<3 || patrol_moves || right_pivots) $fatal(1,"manual ball grip or drive");
            $display("PASS: manual ball rolled forward before descent, load-confirmed lift and deck release");
            $finish;
        end
        pace=300;
        for(teach_id=1;teach_id<=3;teach_id++) begin
            click(95+teach_id); wait(state_word==8 && led[4:3]==1);
            click(95+teach_id); wait(state_word==5 && led[4:3]==1);
            if(dut.program_ram.ram[base+11]!=70+5*teach_id) $fatal(1,"wrong T reference");
        end
        teach_id=1;
        click(80); wait(state_word==4 && led[4:3]==1);
        if(deposits || patrol_moves || completed_drives[12]) $fatal(1,"unexpected pickup during P");
        rounds=1; click(576);
        repeat(2) begin
            wait(state_word==6); pace=18;
            if(dut.program_ram.ram[base+3]!=3 || dut.program_ram.ram[base+11]!=85 ||
               dut.program_ram.ram[base+53]!=(overhead ? 121 : 120)) $fatal(1,"wrong pickup calibration or median Y");
            if(dut.program_ram.ram[base+9]!=(overhead ? 160 : 174) ||
               dut.program_ram.ram[base+4]!=(overhead ? 160 : 174) || (overhead && !center_turns))
                $fatal(1,"wrong final X or missing lying-only correction");
            wait(state_word==11); wait(state_word==1); pace=300;
            wait(state_word==7); cycles++;
        end
        if(!right_pivots || !left_pivots || deposits!=2 || reads<6 || approach_turns<2 || !patrol_moves || !forward_moves)
            $fatal(1,"deposits=%d reads=%d patrol=%d approach=%d",deposits,reads,patrol_moves,forward_moves);
        foreach(completed_drives[i]) if(completed_drives[i]!=2) $fatal(1,"stage %0d executed %0d times",i,completed_drives[i]);
        wait(state_word==6); pace=18;
        if ($test$plusargs("stop_in_return")) begin
            wait(state_word==14 && wheel[4]==1174);
        end else if ($test$plusargs("stop_in_creep")) begin
            wait(state_word==12 && wheel[4]==150);
        end else begin
            wait(goals[9]==613 && goals[8]>=318);
        end
        stop_requested=1; click(128); wait(led[4:3]==3);
        wait(!torque[1] && !torque[2] && !torque[3] && !torque[4]);
        click(320); wait(led[4:3]==0); stop_requested=0;
        wait(pings==10); repeat(1800) @(negedge clk);
        click(64); wait(led[4:3]==1);
        if(goals[8]!=103 || goals[7]!=921 || goals[6]!=512 || goals[15]!=512 || goals[9]!=512)
            $fatal(1,"R + Prepare did not restore the Z pose");
        $display("PASS: T/P, lying-only centering, high wrist rotation, distinct creeps, load thresholds, two drops, 5 s out and back, patrol, stop and recovery");
        $finish;
    end
    initial begin #2000000000; $fatal(1,"timeout state=%d search=%d frames=%d cycles=%d",state_word,search,seq,cycles); end
endmodule
`endif
