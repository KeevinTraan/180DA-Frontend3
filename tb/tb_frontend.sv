`timescale 1ns/1ps

module tb_frontend;

    import rv32_ooo_pkg::*;
    import instruction_memory_pkg::*;
    import frontend_internal_pkg::*;

    logic clk = 1'b0;
    logic rst_n = 1'b0;
    always #5 clk = ~clk;

    instruction_memory_if imem_if ();
    frontend_backend_if   be_if (.clk_i(clk), .rst_ni(rst_n));

    logic [31:0] stat_branches;
    logic [31:0] stat_mispredicts;

    frontend_top #(
        .NUM_CHECKPOINTS (4)
    ) dut (
        .clk_i              (clk),
        .rst_ni             (rst_n),
        .imem_if            (imem_if),
        .be_if              (be_if),
        .stat_branches_o    (stat_branches),
        .stat_mispredicts_o (stat_mispredicts)
    );

    // -------------------------------------------------------------------------
    // Compliant 1-Cycle Synchronous Instruction ROM Model (disabled edges HOLD)
    // -------------------------------------------------------------------------
    localparam int ROM_WORDS = 1024;
    logic [31:0] rom_mem [ROM_WORDS];

    always_ff @(posedge clk) begin
        if (imem_if.read_enable) begin
            int widx;
            widx = int'(imem_if.address[31:2]);
            if (imem_if.address[1:0] != 2'b00 || widx >= ROM_WORDS) begin
                imem_if.data[31:0] <= 32'h0000_0013;
                imem_if.error[0]   <= 1'b1;
            end else begin
                imem_if.data[31:0] <= rom_mem[widx];
                imem_if.error[0]   <= 1'b0;
            end

            if (imem_if.address[1:0] != 2'b00 || (widx + 1) >= ROM_WORDS) begin
                imem_if.data[63:32] <= 32'h0000_0013;
                imem_if.error[1]    <= 1'b1;
            end else begin
                imem_if.data[63:32] <= rom_mem[widx + 1];
                imem_if.error[1]    <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // RV32I + Zicsr Instruction Encoders
    // -------------------------------------------------------------------------
    function automatic logic [31:0] enc_r(
        input logic [6:0] f7, input logic [4:0] rs2, input logic [4:0] rs1,
        input logic [2:0] f3, input logic [4:0] rd
    );
        return {f7, rs2, rs1, f3, rd, 7'b0110011};
    endfunction

    function automatic logic [31:0] enc_i(
        input logic [11:0] imm, input logic [4:0] rs1, input logic [2:0] f3, input logic [4:0] rd
    );
        return {imm, rs1, f3, rd, 7'b0010011};
    endfunction

    function automatic logic [31:0] enc_shift_i(
        input logic [6:0] f7, input logic [4:0] shamt, input logic [4:0] rs1,
        input logic [2:0] f3, input logic [4:0] rd
    );
        return {f7, shamt, rs1, f3, rd, 7'b0010011};
    endfunction

    function automatic logic [31:0] enc_u(
        input logic [19:0] imm20, input logic [4:0] rd, input logic [6:0] opcode
    );
        return {imm20, rd, opcode};
    endfunction

    function automatic logic [31:0] enc_b(
        input logic signed [12:0] offset, input logic [4:0] rs2, input logic [4:0] rs1, input logic [2:0] f3
    );
        return {offset[12], offset[10:5], rs2, rs1, f3, offset[4:1], offset[11], 7'b1100011};
    endfunction

    function automatic logic [31:0] enc_jal(input logic signed [20:0] offset, input logic [4:0] rd);
        return {offset[20], offset[10:1], offset[11], offset[19:12], rd, 7'b1101111};
    endfunction

    function automatic logic [31:0] enc_jalr(
        input logic [11:0] imm, input logic [4:0] rs1, input logic [4:0] rd
    );
        return {imm, rs1, 3'b000, rd, 7'b1100111};
    endfunction

    function automatic logic [31:0] enc_load(
        input logic [11:0] imm, input logic [4:0] rs1, input logic [2:0] f3, input logic [4:0] rd
    );
        return {imm, rs1, f3, rd, 7'b0000011};
    endfunction

    function automatic logic [31:0] enc_store(
        input logic [11:0] imm, input logic [4:0] rs2, input logic [4:0] rs1, input logic [2:0] f3
    );
        return {imm[11:5], rs2, rs1, f3, imm[4:0], 7'b0100011};
    endfunction

    function automatic logic [31:0] enc_csr(
        input logic [11:0] csr_addr, input logic [4:0] rs1_zimm, input logic [2:0] f3, input logic [4:0] rd
    );
        return {csr_addr, rs1_zimm, f3, rd, 7'b1110011};
    endfunction

    // Deterministic 32-bit xorshift PRNG for reproducible randomized stress
    function automatic logic [31:0] next_rng(input logic [31:0] s);
        logic [31:0] x;
        begin
            x = s;
            x = x ^ (x << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            return x;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Continuous Physical-Register Conservation Checker (Catches leaks/dups!)
    // Exact law: For every p in 0..63:
    //   count_in_RAT(p) + count_in_FreeList(p) + count_in_ROB_old_pdst(p) == 1
    // -------------------------------------------------------------------------
    int errors = 0;

    logic [1:0] prev_alloc;
    logic       prev_br_val, prev_br_misp, prev_ckpt_match, prev_ret_free;
    rob_tag_t   prev_br_tag, prev_rob_head, prev_rob_tail;
    phys_reg_t  prev_ret_old, prev_p0, prev_old0, prev_p1, prev_old1;
    logic [3:0] prev_ckpt_v;
    fl_ptr_t    prev_fl_head, prev_fl_tail;

    always_ff @(posedge clk) begin
        prev_alloc      <= dut.u_rename.alloc_count_o;
        prev_br_val     <= be_if.branch_resolve_valid;
        prev_br_misp    <= be_if.branch_mispredict;
        prev_br_tag     <= be_if.branch_result_tag;
        prev_ckpt_match <= dut.u_rename.ckpt_match_found;
        prev_ckpt_v     <= dut.u_rename.ckpt_valid_q;
        prev_ret_free   <= dut.u_rob.retire_free_valid_o;
        prev_ret_old    <= dut.u_rob.retire_old_pdst_o;
        prev_rob_head   <= dut.u_rob.head_q;
        prev_rob_tail   <= dut.u_rob.tail_q;
        prev_fl_head    <= dut.u_rename.fl_head_q;
        prev_fl_tail    <= dut.u_rename.fl_tail_q;
        prev_p0         <= dut.u_rename.alloc_entry0_o.uop.pdst;
        prev_old0       <= dut.u_rename.alloc_entry0_o.old_pdst;
        prev_p1         <= dut.u_rename.alloc_entry1_o.uop.pdst;
        prev_old1       <= dut.u_rename.alloc_entry1_o.old_pdst;
    end

    always_ff @(posedge clk) if (rst_n) begin
        int seen [PHYS_REG_COUNT];
        int fl_cnt;
        for (int p = 0; p < PHYS_REG_COUNT; p++) seen[p] = 0;

        // 1. RAT
        for (int r = 0; r < ARCH_REG_COUNT; r++) begin
            seen[dut.u_rename.rat_q[r]]++;
        end
        // 2. Free List
        fl_cnt = int'(dut.u_rename.fl_count_c);
        for (int k = 0; k < fl_cnt; k++) begin
            logic [FL_IDX_W-1:0] idx;
            idx = dut.u_rename.fl_head_q[FL_IDX_W-1:0] + FL_IDX_W'(k);
            seen[dut.u_rename.fl_mem_q[idx]]++;
        end
        // 3. Uncommitted ROB old_pdst
        for (int i = 0; i < ROB_ENTRY_COUNT; i++) begin
            if (dut.u_rob.rob_q[i].valid && dut.u_rob.rob_q[i].uop.has_destination) begin
                seen[dut.u_rob.rob_q[i].old_pdst]++;
            end
        end

        for (int p = 0; p < PHYS_REG_COUNT; p++) begin
            if (seen[p] != 1) begin
                $display("FAIL [t=%0t] Phys reg p%0d count=%0d (expected 1)!", $time, p, seen[p]);
                if (errors == 0) begin
                    $display("  PREV: alloc=%0d (p0=%0d/old0=%0d, p1=%0d/old1=%0d) ret_free=%0b(old=p%0d) br_val=%0b misp=%0b tag=%0h ckpt_v=%b match=%0b fl=%0d..%0d rob=%0h..%0h",
                             prev_alloc, prev_p0, prev_old0, prev_p1, prev_old1,
                             prev_ret_free, prev_ret_old, prev_br_val, prev_br_misp, prev_br_tag,
                             prev_ckpt_v, prev_ckpt_match, prev_fl_head, prev_fl_tail, prev_rob_head, prev_rob_tail);
                    $display("  NOW : fl=%0d..%0d (cnt=%0d) rob=%0h..%0h ckpt_v=%b",
                             dut.u_rename.fl_head_q, dut.u_rename.fl_tail_q, fl_cnt,
                             dut.u_rob.head_q, dut.u_rob.tail_q, dut.u_rename.ckpt_valid_q);
                    for (int i = 0; i < ROB_ENTRY_COUNT; i++) begin
                        if (dut.u_rob.rob_q[i].valid)
                            $display("    ROB[%02d] tag=%0h pc=%08h dst=%0b pdst=p%0d old=p%0d",
                                     i, dut.u_rob.rob_q[i].uop.rob_tag, dut.u_rob.rob_q[i].uop.decoded.pc,
                                     dut.u_rob.rob_q[i].uop.has_destination, dut.u_rob.rob_q[i].uop.pdst,
                                     dut.u_rob.rob_q[i].old_pdst);
                    end
                end
                errors++;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------
    task automatic clear_rom();
        for (int i = 0; i < ROM_WORDS; i++) rom_mem[i] = enc_i(12'd0, 5'd0, 3'b000, 5'd0); // NOP
    endtask

    task automatic idle_backend();
        be_if.dispatch_accept_count = 2'd0;
        be_if.completion_valid_0    = 1'b0;
        be_if.completion_valid_1    = 1'b0;
        be_if.completion_0          = '0;
        be_if.completion_1          = '0;
        be_if.branch_resolve_valid  = 1'b0;
        be_if.branch_mispredict     = 1'b0;
        be_if.branch_result_tag     = '0;
        be_if.branch_result_pc      = '0;
    endtask

    task automatic do_reset();
        idle_backend();
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
    endtask

    task automatic check_cond(input logic cond, input string msg);
        if (!cond) begin
            $display("FAIL %s", msg);
            errors++;
        end
    endtask

    typedef struct {
        rob_tag_t    rob_tag;
        logic [31:0] pc;
        logic [31:0] pred_next_pc;
        logic [31:0] target_pc;
        logic        is_cf;
        logic        is_jal;
        logic        completed;
        logic        resolved;
    } sb_entry_t;

    // -------------------------------------------------------------------------
    // Test Suite
    // -------------------------------------------------------------------------
    initial begin
        $display("=== UCLA ECE 180 Frontend Verification Suite ===");

        // =====================================================================
        // UT-03: Intra-Bundle RAW & WAW Bypass + Partial Backend Acceptance
        // =====================================================================
        clear_rom();
        // Bundle 0 (PC 0x0, 0x4): RAW hazard
        //   Lane 0: ADD x1, x2, x3
        //   Lane 1: SUB x4, x1, x5  -> psrc1 MUST equal Lane 0's pdst!
        rom_mem[0] = enc_r(7'b0000000, 5'd3, 5'd2, 3'b000, 5'd1);
        rom_mem[1] = enc_r(7'b0100000, 5'd5, 5'd1, 3'b000, 5'd4);
        // Bundle 1 (PC 0x8, 0xC): WAW hazard
        //   Lane 0: ADD x1, x2, x3
        //   Lane 1: OR  x1, x4, x5  -> ROB old_pdst of Lane 1 MUST equal Lane 0's pdst!
        rom_mem[2] = enc_r(7'b0000000, 5'd3, 5'd2, 3'b000, 5'd1);
        rom_mem[3] = enc_r(7'b0000000, 5'd5, 5'd4, 3'b110, 5'd1);

        do_reset();

        // Wait for Bundle 0 to appear at dispatch
        while (be_if.dispatch_count < 2'd2) @(posedge clk);
        if (be_if.dispatch_bundle.lane1.psrc1 !== be_if.dispatch_bundle.lane0.pdst) begin
            $display("FAIL UT-03 RAW: lane1.psrc1=%0d != lane0.pdst=%0d",
                     be_if.dispatch_bundle.lane1.psrc1, be_if.dispatch_bundle.lane0.pdst);
            errors++;
        end else begin
            $display("  ok   UT-03a RAW bypass (p%0d forwarded to lane1.psrc1)",
                     be_if.dispatch_bundle.lane0.pdst);
        end

        // Test Partial Dispatch Acceptance: accept ONLY Lane 0 (count=1)
        begin
            rob_tag_t saved_lane1_tag;
            saved_lane1_tag = be_if.dispatch_bundle.lane1.rob_tag;
            @(negedge clk);
            be_if.dispatch_accept_count = 2'd1;
            @(posedge clk);
            @(negedge clk);
            be_if.dispatch_accept_count = 2'd0;
            #1;
            if (be_if.dispatch_bundle.lane0.rob_tag !== saved_lane1_tag) begin
                $display("FAIL Partial Dispatch: lane0 tag=%0h != old lane1 tag=%0h",
                         be_if.dispatch_bundle.lane0.rob_tag, saved_lane1_tag);
                errors++;
            end else begin
                $display("  ok   Partial dispatch (accept=1 shifted lane1 -> lane0 cleanly)");
            end
        end

        // Accept remaining SUB (lane0) + first ADD of Bundle 1 (lane1)
        @(negedge clk); be_if.dispatch_accept_count = 2'd2;
        @(posedge clk);
        @(negedge clk); be_if.dispatch_accept_count = 2'd1; // Accept OR of Bundle 1
        @(posedge clk);
        @(negedge clk); idle_backend();

        // Check WAW in ROB entries 2 and 3
        if (dut.u_rob.rob_q[3].old_pdst !== dut.u_rob.rob_q[2].uop.pdst) begin
            $display("FAIL UT-03 WAW: rob[3].old_pdst=%0d != rob[2].pdst=%0d",
                     dut.u_rob.rob_q[3].old_pdst, dut.u_rob.rob_q[2].uop.pdst);
            errors++;
        end else begin
            $display("  ok   UT-03b WAW bypass (rob[3].old_pdst=p%0d == rob[2].pdst)",
                     dut.u_rob.rob_q[3].old_pdst);
        end

        // =====================================================================
        // UT-01 & UT-04: Sequential Fetch with Random Stalls + ROB Wrap-Around
        //                + Out-of-Order Completion + In-Order Retirement
        // =====================================================================
        clear_rom();
        for (int i = 0; i < 64; i++) begin
            rom_mem[i] = enc_i(12'(i), 5'd0, 3'b000, 5'((i % 31) + 1)); // ADDI x(1..31), x0, i
        end
        do_reset();

        begin
            rob_tag_t dispatched_q[$];
            int       retired_cnt = 0;
            rob_tag_t exp_retire  = '0;
            logic [31:0] exp_pc   = 32'h0;

            for (int cyc = 0; cyc < 180 && retired_cnt < 40; cyc++) begin
                @(negedge clk);
                idle_backend();
                

                // Random partial/full/stall acceptance (0, 1, or 2)
                if (be_if.dispatch_count > 0) begin
                    int req;
                    req = cyc % 3; // exercises 0, 1, 2
                    if (req > int'(be_if.dispatch_count)) req = int'(be_if.dispatch_count);
                    be_if.dispatch_accept_count = lane_count_t'(req);

                    if (req >= 1) begin
                        if (be_if.dispatch_bundle.lane0.decoded.pc !== exp_pc) begin
                            $display("FAIL UT-01 PC mismatch: got %08h exp %08h",
                                     be_if.dispatch_bundle.lane0.decoded.pc, exp_pc);
                            errors++;
                        end
                        exp_pc += 32'd4;
                        dispatched_q.push_back(be_if.dispatch_bundle.lane0.rob_tag);
                    end
                    if (req == 2) begin
                        if (be_if.dispatch_bundle.lane1.decoded.pc !== exp_pc) begin
                            $display("FAIL UT-01 PC mismatch lane1: got %08h exp %08h",
                                     be_if.dispatch_bundle.lane1.decoded.pc, exp_pc);
                            errors++;
                        end
                        exp_pc += 32'd4;
                        dispatched_q.push_back(be_if.dispatch_bundle.lane1.rob_tag);
                    end
                end

                // Complete out-of-order: pop from back of queue every other cycle
                if (dispatched_q.size() >= 2 && (cyc % 2 == 0)) begin
                    be_if.completion_valid_0   = 1'b1;
                    be_if.completion_0.rob_tag = dispatched_q.pop_back();
                    be_if.completion_valid_1   = 1'b1;
                    be_if.completion_1.rob_tag = dispatched_q.pop_front();
                end else if (dispatched_q.size() >= 1) begin
                    be_if.completion_valid_0   = 1'b1;
                    be_if.completion_0.rob_tag = dispatched_q.pop_back();
                end

                @(posedge clk);
                if (be_if.retire_valid) begin
                    if (be_if.retire_tag !== exp_retire) begin
                        $display("FAIL UT-04 retire order: got %0h exp %0h",
                                 be_if.retire_tag, exp_retire);
                        errors++;
                    end
                    exp_retire = increment_rob_tag(exp_retire, 2'd1);
                    retired_cnt++;
                end
            end

            if (retired_cnt >= 40)
                $display("  ok   UT-01 & UT-04 (%0d instructions fetched/stalled/retired across ROB wraparound)", retired_cnt);
            else begin
                $display("FAIL UT-01/UT-04 only retired %0d instructions", retired_cnt);
                errors++;
            end
        end

        // =====================================================================
        // IT-05 + OOO Branch Resolution
        // =====================================================================
        clear_rom();
        // PC 0x00: ADDI x1, x0, 10   (I0 - older inst that will retire ON mispredict cycle!)
        // PC 0x04: BEQ  x0, x0, +28  (B1 - jumps to 0x20; initially BTB miss -> mispredicts!)
        // PC 0x08: ADDI x2, x0, 20   (wrong path)
        // PC 0x0C: BEQ  x1, x2, +16  (B2 - younger nested branch -> resolves OOO before B1!)
        // PC 0x10: BEQ  x1, x2, +12  (B3 - second nested branch in dual-branch stress)
        // PC 0x14: ADDI x3, x0, 30   (wrong path)
        // PC 0x20 (word 8): ADDI x6, x0, 99  (correct target of B1!)
        // PC 0x24 (word 9): JAL  x0, -36
        rom_mem[0] = enc_i(12'd10, 5'd0, 3'b000, 5'd1);
        rom_mem[1] = enc_b(13'sd28, 5'd0, 5'd0, 3'b000);
        rom_mem[2] = enc_i(12'd20, 5'd0, 3'b000, 5'd2);
        rom_mem[3] = enc_b(13'sd16, 5'd2, 5'd1, 3'b000);
        rom_mem[4] = enc_b(13'sd12, 5'd2, 5'd1, 3'b000);
        rom_mem[5] = enc_i(12'd30, 5'd0, 3'b000, 5'd3);
        rom_mem[8] = enc_i(12'd99, 5'd0, 3'b000, 5'd6);
        rom_mem[9] = enc_jal(-21'sd36, 5'd0);

        do_reset();

        begin
            rob_tag_t tag_i0, tag_b1, tag_b2;
            int       accepted = 0;

            // Dispatch first 6 instructions (I0, B1, wrong-path ADDI, B2, B3, wrong-path ADDI)
            while (accepted < 6) begin
                @(negedge clk);
                idle_backend();
                if (be_if.dispatch_count > 0) begin
                    int take = int'(be_if.dispatch_count);
                    if (accepted + take > 6) take = 6 - accepted;
                    be_if.dispatch_accept_count = lane_count_t'(take);
                    for (int k = 0; k < take; k++) begin
                        renamed_uop_t u = (k == 0) ? be_if.dispatch_bundle.lane0
                                                   : be_if.dispatch_bundle.lane1;
                        if (accepted + k == 0) tag_i0 = u.rob_tag;
                        if (accepted + k == 1) tag_b1 = u.rob_tag;
                        if (accepted + k == 3) tag_b2 = u.rob_tag;
                    end
                    accepted += take;
                end
                @(posedge clk);
            end

            // Step A: Resolve YOUNGER branch B2 correctly BEFORE B1 (OOO branch resolution!)
            @(negedge clk);
            idle_backend();
            be_if.branch_resolve_valid = 1'b1;
            be_if.branch_mispredict    = 1'b0;
            be_if.branch_result_tag    = tag_b2;
            be_if.branch_result_pc     = 32'h0000_0010;
            be_if.completion_valid_0   = 1'b1;
            be_if.completion_0.rob_tag = tag_i0; // Complete I0 so it retires on NEXT cycle!
            @(posedge clk);

            // Step B (IT-05): On THIS exact cycle, I0 is retiring at head_q AND B1 mispredicts!
            @(negedge clk);
            idle_backend();
            if (!be_if.retire_valid || be_if.retire_tag !== tag_i0) begin
                $display("FAIL IT-05 setup: expected I0 retiring during B1 mispredict");
                errors++;
            end
            be_if.branch_resolve_valid = 1'b1;
            be_if.branch_mispredict    = 1'b1;
            be_if.branch_result_tag    = tag_b1;
            be_if.branch_result_pc     = 32'h0000_0020; // Redirect to word 8
            be_if.completion_valid_0   = 1'b1;
            be_if.completion_0.rob_tag = tag_b1;
            @(posedge clk);
            @(negedge clk);
            idle_backend();

            // Wait for redirected instruction at PC 0x20 to arrive at dispatch
            repeat (10) begin
                @(posedge clk);
                if (be_if.dispatch_count >= 2'd1) begin
                    if (be_if.dispatch_bundle.lane0.decoded.pc === 32'h0000_0020) begin
                        $display("  ok   IT-05 (simultaneous I0 retire + OOO B2 resolve + B1 mispredict -> PC 0x20)");
                        break;
                    end else begin
                        $display("FAIL IT-05 redirect PC=%08h (expected 00000020)",
                                 be_if.dispatch_bundle.lane0.decoded.pc);
                        errors++;
                        break;
                    end
                end
            end
        end

        // =====================================================================
        // UT-02: Train GShare + BTB on a 2-instruction loop (BEQ -> JAL -> BEQ)
        //        and confirm Lane 0 predicted-taken masks Lane 1 (PC 0x04)
        // =====================================================================
        clear_rom();
        // PC 0x00: BEQ  x0, x0, +16  (taken -> 0x10)
        // PC 0x04: ADDI x7, x0, 55   (fall-through -> MUST be masked once trained!)
        // PC 0x10: JAL  x0, -16      (unconditional -> 0x00)
        // PC 0x14: ADDI x8, x0, 77   (fall-through -> masked once JAL is in BTB!)
        rom_mem[0] = enc_b(13'sd16, 5'd0, 5'd0, 3'b000);
        rom_mem[1] = enc_i(12'd55, 5'd0, 3'b000, 5'd7);
        rom_mem[4] = enc_jal(-21'sd16, 5'd0);
        rom_mem[5] = enc_i(12'd77, 5'd0, 3'b000, 5'd8);
        do_reset();

        begin
            logic ut02_pass = 1'b0;
            for (int iter = 0; iter < 40 && !ut02_pass; iter++) begin
                renamed_uop_t u;
                while (be_if.dispatch_count == 2'd0) @(posedge clk);

                // If PC 0x00 predicted taken to 0x10, wait for 0x10 to enter Lane 1
                if (be_if.dispatch_bundle.lane0.decoded.pc === 32'h0000_0000 &&
                    be_if.dispatch_bundle.lane0.decoded.predicted_next_pc === 32'h0000_0010) begin
                    while (be_if.dispatch_count < 2'd2) @(posedge clk);
                    if (be_if.dispatch_bundle.lane1.decoded.pc === 32'h0000_0010) begin
                        $display("  ok   UT-02 (GShare+BTB converged on iter %0d: masked PC 0x04, jumped straight to PC 0x10)", iter);
                        ut02_pass = 1'b1;
                        break;
                    end
                end

                // Accept Lane 0 and resolve it in the backend
                u = be_if.dispatch_bundle.lane0;
                @(negedge clk);
                idle_backend();
                be_if.dispatch_accept_count = 2'd1;
                @(posedge clk);

                @(negedge clk);
                idle_backend();
                be_if.completion_valid_0   = 1'b1;
                be_if.completion_0.rob_tag = u.rob_tag;
                if (u.decoded.pc === 32'h0000_0000) begin
                    be_if.branch_resolve_valid = 1'b1;
                    be_if.branch_result_tag    = u.rob_tag;
                    be_if.branch_result_pc     = 32'h0000_0010;
                    be_if.branch_mispredict    = (u.decoded.predicted_next_pc !== 32'h0000_0010);
                end else if (u.decoded.pc === 32'h0000_0010) begin
                    be_if.branch_resolve_valid = 1'b1;
                    be_if.branch_result_tag    = u.rob_tag;
                    be_if.branch_result_pc     = 32'h0000_0000;
                    be_if.branch_mispredict    = (u.decoded.predicted_next_pc !== 32'h0000_0000);
                end
                @(posedge clk);
                @(negedge clk);
                idle_backend();
            end

            if (!ut02_pass) begin
                $display("FAIL UT-02: GShare+BTB did not converge to mask PC 0x04");
                errors++;
            end
        end

        // =====================================================================
        // UT-05: Full RV32I + Zicsr Decoder Sweep, Illegal Ops, & Fetch Error
        // =====================================================================
        clear_rom();
        rom_mem[0]  = enc_u(20'h12345, 5'd1, 7'b0110111);                // LUI
        rom_mem[1]  = enc_u(20'h00010, 5'd2, 7'b0010111);                // AUIPC
        rom_mem[2]  = enc_jal(21'sd16, 5'd3);                            // JAL
        rom_mem[3]  = enc_jalr(12'hFFC, 5'd1, 5'd4);                     // JALR (-4)
        rom_mem[4]  = enc_b(13'sd8,  5'd2, 5'd1, 3'b000);                // BEQ
        rom_mem[5]  = enc_b(-13'sd8, 5'd2, 5'd1, 3'b001);                // BNE
        rom_mem[6]  = enc_b(13'sd12, 5'd2, 5'd1, 3'b100);                // BLT
        rom_mem[7]  = enc_b(13'sd16, 5'd2, 5'd1, 3'b101);                // BGE
        rom_mem[8]  = enc_b(13'sd20, 5'd2, 5'd1, 3'b110);                // BLTU
        rom_mem[9]  = enc_b(13'sd24, 5'd2, 5'd1, 3'b111);                // BGEU
        rom_mem[10] = enc_load(12'hFFF, 5'd1, 3'b000, 5'd5);             // LB (-1)
        rom_mem[11] = enc_load(12'd2,   5'd1, 3'b001, 5'd6);             // LH
        rom_mem[12] = enc_load(12'd4,   5'd1, 3'b010, 5'd7);             // LW
        rom_mem[13] = enc_load(12'd1,   5'd1, 3'b100, 5'd8);             // LBU
        rom_mem[14] = enc_load(12'd2,   5'd1, 3'b101, 5'd9);             // LHU
        rom_mem[15] = enc_store(12'd3,  5'd2, 5'd1, 3'b000);             // SB
        rom_mem[16] = enc_store(12'hFFE,5'd2, 5'd1, 3'b001);             // SH (-2)
        rom_mem[17] = enc_store(12'd8,  5'd2, 5'd1, 3'b010);             // SW
        rom_mem[18] = enc_i(12'hFFB, 5'd1, 3'b000, 5'd10);               // ADDI (-5)
        rom_mem[19] = enc_i(12'd7,   5'd1, 3'b010, 5'd11);               // SLTI
        rom_mem[20] = enc_i(12'd9,   5'd1, 3'b011, 5'd12);               // SLTIU
        rom_mem[21] = enc_i(12'd15,  5'd1, 3'b100, 5'd13);               // XORI
        rom_mem[22] = enc_i(12'd16,  5'd1, 3'b110, 5'd14);               // ORI
        rom_mem[23] = enc_i(12'd31,  5'd1, 3'b111, 5'd15);               // ANDI
        rom_mem[24] = enc_shift_i(7'b0000000, 5'd5, 5'd1, 3'b001, 5'd16);// SLLI
        rom_mem[25] = enc_shift_i(7'b0000000, 5'd6, 5'd1, 3'b101, 5'd17);// SRLI
        rom_mem[26] = enc_shift_i(7'b0100000, 5'd7, 5'd1, 3'b101, 5'd18);// SRAI
        rom_mem[27] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b000, 5'd19);      // ADD
        rom_mem[28] = enc_r(7'b0100000, 5'd2, 5'd1, 3'b000, 5'd20);      // SUB
        rom_mem[29] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b001, 5'd21);      // SLL
        rom_mem[30] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b010, 5'd22);      // SLT
        rom_mem[31] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b011, 5'd23);      // SLTU
        rom_mem[32] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b100, 5'd24);      // XOR
        rom_mem[33] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b101, 5'd25);      // SRL
        rom_mem[34] = enc_r(7'b0100000, 5'd2, 5'd1, 3'b101, 5'd26);      // SRA
        rom_mem[35] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b110, 5'd27);      // OR
        rom_mem[36] = enc_r(7'b0000000, 5'd2, 5'd1, 3'b111, 5'd28);      // AND
        rom_mem[37] = 32'h0000_000F;                                     // FENCE
        rom_mem[38] = enc_csr(12'h300, 5'd1, 3'b001, 5'd29);             // CSRRW
        rom_mem[39] = enc_csr(12'h301, 5'd2, 3'b010, 5'd30);             // CSRRS
        rom_mem[40] = enc_csr(12'h302, 5'd3, 3'b011, 5'd31);             // CSRRC
        rom_mem[41] = enc_csr(12'h303, 5'd5, 3'b101, 5'd1);              // CSRRWI
        rom_mem[42] = enc_csr(12'h304, 5'd6, 3'b110, 5'd2);              // CSRRSI
        rom_mem[43] = enc_csr(12'h305, 5'd7, 3'b111, 5'd3);              // CSRRCI
        rom_mem[44] = 32'hFFFF_FFFF;                                     // Illegal opcode
        rom_mem[45] = enc_shift_i(7'b0000001, 5'd5, 5'd1, 3'b001, 5'd4); // Illegal SLLI funct7
        rom_mem[46] = enc_b(13'sd8, 5'd2, 5'd1, 3'b010);                 // Illegal branch funct3
        rom_mem[47] = enc_i(12'd1, 5'd1, 3'b000, 5'd0);                  // ADDI x0 (no dest)
        rom_mem[48] = enc_b(13'sd8, 5'd0, 5'd0, 3'b000);                 // Branch used to redirect OOB

        do_reset();

        begin
            int errs_before;
            errs_before = errors;

            for (int idx = 0; idx < 48; idx++) begin
                renamed_uop_t u;
                decoded_uop_t d;

                while (be_if.dispatch_count == 2'd0) @(posedge clk);
                u = be_if.dispatch_bundle.lane0;
                d = u.decoded;

                case (idx)
                    0:  check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_PASS_B && d.operand_a_sel == OPA_ZERO && d.operand_b_sel == OPB_IMM && d.immediate == 32'h1234_5000 && d.writes_rd && !d.illegal, "UT-05 LUI");
                    1:  check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_ADD && d.operand_a_sel == OPA_PC && d.operand_b_sel == OPB_IMM && d.immediate == 32'h0001_0000 && d.writes_rd, "UT-05 AUIPC");
                    2:  check_cond(d.uop_class == UOP_JUMP && d.branch_op == BR_JAL && d.operand_a_sel == OPA_PC && d.operand_b_sel == OPB_FOUR && d.immediate == 32'd16 && d.writes_rd, "UT-05 JAL");
                    3:  check_cond(d.uop_class == UOP_JUMP && d.branch_op == BR_JALR && d.uses_rs1 && d.immediate == 32'hFFFF_FFFC && d.writes_rd, "UT-05 JALR");
                    4:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BEQ && d.uses_rs1 && d.uses_rs2 && d.immediate == 32'd8 && !d.writes_rd, "UT-05 BEQ");
                    5:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BNE && d.immediate == 32'hFFFF_FFF8, "UT-05 BNE");
                    6:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BLT && d.immediate == 32'd12, "UT-05 BLT");
                    7:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BGE && d.immediate == 32'd16, "UT-05 BGE");
                    8:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BLTU && d.immediate == 32'd20, "UT-05 BLTU");
                    9:  check_cond(d.uop_class == UOP_BRANCH && d.branch_op == BR_BGEU && d.immediate == 32'd24, "UT-05 BGEU");
                    10: check_cond(d.uop_class == UOP_LOAD && d.mem_cmd == MEM_LOAD && d.mem_size == MEM_BYTE && !d.load_unsigned && d.immediate == 32'hFFFF_FFFF && d.writes_rd, "UT-05 LB");
                    11: check_cond(d.uop_class == UOP_LOAD && d.mem_size == MEM_HALF && !d.load_unsigned && d.immediate == 32'd2, "UT-05 LH");
                    12: check_cond(d.uop_class == UOP_LOAD && d.mem_size == MEM_WORD && !d.load_unsigned && d.immediate == 32'd4, "UT-05 LW");
                    13: check_cond(d.uop_class == UOP_LOAD && d.mem_size == MEM_BYTE && d.load_unsigned, "UT-05 LBU");
                    14: check_cond(d.uop_class == UOP_LOAD && d.mem_size == MEM_HALF && d.load_unsigned, "UT-05 LHU");
                    15: check_cond(d.uop_class == UOP_STORE && d.mem_cmd == MEM_STORE && d.mem_size == MEM_BYTE && !d.writes_rd && d.immediate == 32'd3, "UT-05 SB");
                    16: check_cond(d.uop_class == UOP_STORE && d.mem_size == MEM_HALF && d.immediate == 32'hFFFF_FFFE, "UT-05 SH");
                    17: check_cond(d.uop_class == UOP_STORE && d.mem_size == MEM_WORD && d.immediate == 32'd8, "UT-05 SW");
                    18: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_ADD && d.operand_b_sel == OPB_IMM && d.immediate == 32'hFFFF_FFFB, "UT-05 ADDI");
                    19: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLT && d.immediate == 32'd7, "UT-05 SLTI");
                    20: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLTU && d.immediate == 32'd9, "UT-05 SLTIU");
                    21: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_XOR && d.immediate == 32'd15, "UT-05 XORI");
                    22: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_OR && d.immediate == 32'd16, "UT-05 ORI");
                    23: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_AND && d.immediate == 32'd31, "UT-05 ANDI");
                    24: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLL && d.immediate == 32'd5, "UT-05 SLLI");
                    25: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SRL && d.immediate == 32'd6, "UT-05 SRLI");
                    26: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SRA && d.immediate == 32'd7, "UT-05 SRAI");
                    27: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_ADD && d.operand_b_sel == OPB_RS2, "UT-05 ADD");
                    28: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SUB, "UT-05 SUB");
                    29: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLL, "UT-05 SLL");
                    30: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLT, "UT-05 SLT");
                    31: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SLTU, "UT-05 SLTU");
                    32: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_XOR, "UT-05 XOR");
                    33: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SRL, "UT-05 SRL");
                    34: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_SRA, "UT-05 SRA");
                    35: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_OR, "UT-05 OR");
                    36: check_cond(d.uop_class == UOP_ALU && d.alu_op == ALU_AND, "UT-05 AND");
                    37: check_cond(d.uop_class == UOP_ALU && d.operand_a_sel == OPA_ZERO && d.operand_b_sel == OPB_ZERO && !d.writes_rd, "UT-05 FENCE");
                    38: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RW && !d.csr_uses_immediate && d.csr_address == 12'h300 && d.uses_rs1, "UT-05 CSRRW");
                    39: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RS && !d.csr_uses_immediate && d.csr_address == 12'h301, "UT-05 CSRRS");
                    40: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RC && !d.csr_uses_immediate && d.csr_address == 12'h302, "UT-05 CSRRC");
                    41: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RW && d.csr_uses_immediate && d.csr_immediate == 5'd5 && !d.uses_rs1, "UT-05 CSRRWI");
                    42: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RS && d.csr_uses_immediate && d.csr_immediate == 5'd6, "UT-05 CSRRSI");
                    43: check_cond(d.uop_class == UOP_CSR && d.csr_cmd == CSR_RC && d.csr_uses_immediate && d.csr_immediate == 5'd7, "UT-05 CSRRCI");
                    44: check_cond(d.uop_class == UOP_INVALID && d.illegal && !d.writes_rd, "UT-05 illegal opcode");
                    45: check_cond(d.uop_class == UOP_INVALID && d.illegal, "UT-05 illegal shift");
                    46: check_cond(d.uop_class == UOP_INVALID && d.illegal, "UT-05 illegal branch");
                    47: check_cond(!d.writes_rd && !u.has_destination && u.pdst == 6'd0, "UT-05 x0 never renamed");
                    default: ;
                endcase

                @(negedge clk);
                idle_backend();
                be_if.dispatch_accept_count = 2'd1;
                @(posedge clk);

                @(negedge clk);
                idle_backend();
                be_if.completion_valid_0   = 1'b1;
                be_if.completion_0.rob_tag = u.rob_tag;
                if (is_control_flow(d)) begin
                    be_if.branch_resolve_valid = 1'b1;
                    be_if.branch_mispredict    = 1'b0;
                    be_if.branch_result_tag    = u.rob_tag;
                    be_if.branch_result_pc     = d.predicted_next_pc;
                end
                @(posedge clk);
                @(negedge clk);
                idle_backend();
            end

            begin
                rob_tag_t btag;
                while (be_if.dispatch_count == 2'd0) @(posedge clk);
                btag = be_if.dispatch_bundle.lane0.rob_tag;
                @(negedge clk); be_if.dispatch_accept_count = 2'd1;
                @(posedge clk);
                @(negedge clk);
                idle_backend();
                be_if.completion_valid_0   = 1'b1;
                be_if.completion_0.rob_tag = btag;
                be_if.branch_resolve_valid = 1'b1;
                be_if.branch_mispredict    = 1'b1;
                be_if.branch_result_tag    = btag;
                be_if.branch_result_pc     = 32'h0000_1000;
                @(posedge clk);
                @(negedge clk);
                idle_backend();

                while (be_if.dispatch_count == 2'd0) @(posedge clk);
                check_cond(be_if.dispatch_bundle.lane0.decoded.pc === 32'h0000_1000 &&
                           be_if.dispatch_bundle.lane0.decoded.fetch_error === 1'b1 &&
                           be_if.dispatch_bundle.lane0.decoded.illegal === 1'b0,
                           "UT-05 ROM fetch_error propagation");
            end

            if (errors == errs_before)
                $display("  ok   UT-05 (48 RV32I+Zicsr ops, illegal encodings, x0 guard, and ROM fetch_error verified)");
        end

        // =====================================================================
        // IT-06: 4-Branch Checkpoint Saturation + Dual-Branch with 1 Free Slot
        // =====================================================================
        clear_rom();
        rom_mem[0]  = enc_b(13'sd64, 5'd2, 5'd1, 3'b000);
        rom_mem[1]  = enc_b(13'sd60, 5'd2, 5'd1, 3'b000);
        rom_mem[2]  = enc_i(12'd1,   5'd0, 3'b000, 5'd1);
        rom_mem[3]  = enc_b(13'sd52, 5'd2, 5'd1, 3'b000);
        rom_mem[4]  = enc_b(13'sd48, 5'd2, 5'd1, 3'b000);
        rom_mem[5]  = enc_b(13'sd44, 5'd2, 5'd1, 3'b000);
        rom_mem[6]  = enc_i(12'd2,   5'd0, 3'b000, 5'd2);
        rom_mem[7]  = enc_i(12'd3,   5'd0, 3'b000, 5'd3);
        rom_mem[16] = enc_i(12'd42,  5'd0, 3'b000, 5'd9);

        do_reset();

        begin
            int          errs_before;
            int          accepted = 0;
            rob_tag_t    tag_b0, tag_b1;
            logic [31:0] seen_pcs[$];

            errs_before = errors;

            for (int cyc = 0; cyc < 25; cyc++) begin
                @(negedge clk);
                idle_backend();
                if (be_if.dispatch_count > 0) begin
                    int take;
                    take = int'(be_if.dispatch_count);
                    be_if.dispatch_accept_count = lane_count_t'(take);
                    for (int k = 0; k < take; k++) begin
                        renamed_uop_t u;
                        u = (k == 0) ? be_if.dispatch_bundle.lane0 : be_if.dispatch_bundle.lane1;
                        seen_pcs.push_back(u.decoded.pc);
                        if (u.decoded.pc == 32'h0000_0000) tag_b0 = u.rob_tag;
                        if (u.decoded.pc == 32'h0000_0004) tag_b1 = u.rob_tag;
                        accepted++;
                    end
                end
                @(posedge clk);
            end

            check_cond(accepted == 5, "IT-06 expected exactly 5 instructions before 4-ckpt stall");
            check_cond(dut.u_rename.ckpt_valid_q == 4'b1111, "IT-06 all 4 checkpoint slots occupied");
            check_cond(dut.u_rename.lane0_consumed_q == 1'b1, "IT-06 dual-branch lane0 consumed, lane1 held");

            @(negedge clk);
            idle_backend();
            be_if.branch_resolve_valid = 1'b1;
            be_if.branch_mispredict    = 1'b0;
            be_if.branch_result_tag    = tag_b1;
            be_if.branch_result_pc     = 32'h0000_0008;
            @(posedge clk);

            for (int cyc = 0; cyc < 10 && accepted < 8; cyc++) begin
                @(negedge clk);
                idle_backend();
                if (be_if.dispatch_count > 0) begin
                    int take;
                    take = int'(be_if.dispatch_count);
                    if (accepted + take > 8) take = 8 - accepted;
                    be_if.dispatch_accept_count = lane_count_t'(take);
                    for (int k = 0; k < take; k++) begin
                        renamed_uop_t u;
                        u = (k == 0) ? be_if.dispatch_bundle.lane0 : be_if.dispatch_bundle.lane1;
                        seen_pcs.push_back(u.decoded.pc);
                        accepted++;
                    end
                end
                @(posedge clk);
            end

            check_cond(accepted == 8 && seen_pcs[5] == 32'h0000_0014 && seen_pcs[6] == 32'h0000_0018,
                       "IT-06 B4 un-stalled cleanly after OOO B1 free");
            check_cond(dut.u_rename.ckpt_valid_q == 4'b1111, "IT-06 all 4 slots refilled with B0/B2/B3/B4");

            @(negedge clk);
            idle_backend();
            be_if.branch_resolve_valid = 1'b1;
            be_if.branch_mispredict    = 1'b1;
            be_if.branch_result_tag    = tag_b0;
            be_if.branch_result_pc     = 32'h0000_0040;
            be_if.completion_valid_0   = 1'b1;
            be_if.completion_0.rob_tag = tag_b0;
            @(posedge clk);
            @(negedge clk);
            idle_backend();

            check_cond(dut.u_rename.ckpt_valid_q == 4'b0000, "IT-06 oldest mispredict cleared all 4 checkpoints");

            while (be_if.dispatch_count == 2'd0) @(posedge clk);
            check_cond(be_if.dispatch_bundle.lane0.decoded.pc === 32'h0000_0040,
                       "IT-06 redirected to 0x40 after 4-branch flush");

            if (errors == errs_before)
                $display("  ok   IT-06 (4-branch saturation, dual-branch 1-slot stall/resume, and 4-slot rollback)");
        end

        // =====================================================================
        // ST-01: 5,000-Cycle Randomized Stress Regression
        // =====================================================================
        clear_rom();
        begin
            logic [31:0] rng = 32'hCAFE_BABE;
            logic [31:0] rom_target [ROM_WORDS];
            logic        rom_is_jal [ROM_WORDS];
            sb_entry_t   inflight[$];
            logic [31:0] exp_pc = 32'h0;
            int          errs_before;
            int          st_dispatched = 0;
            int          st_retired    = 0;
            int          st_resolves   = 0;
            int          st_mispredicts = 0;
            int          st_sim_ret_misp = 0;

            errs_before = errors;

            for (int i = 0; i < ROM_WORDS; i++) begin
                rom_target[i] = 32'd0;
                rom_is_jal[i] = 1'b0;
            end

            for (int w = 0; w < 254; w++) begin
                int kind, tw, off_b;
                logic [4:0] rd, rs1, rs2;
                rng  = next_rng(rng);
                kind = int'(rng[3:0]);
                rd   = rng[8:4];
                rs1  = rng[13:9];
                rs2  = rng[18:14];

                if (kind < 6) begin
                    unique case (rng[21:20])
                        2'd0: rom_mem[w] = enc_r(7'b0000000, rs2, rs1, 3'b000, rd);
                        2'd1: rom_mem[w] = enc_r(7'b0100000, rs2, rs1, 3'b000, rd);
                        2'd2: rom_mem[w] = enc_r(7'b0000000, rs2, rs1, 3'b100, rd);
                        2'd3: rom_mem[w] = enc_r(7'b0000000, rs2, rs1, 3'b110, rd);
                    endcase
                end else if (kind < 10) begin
                    rom_mem[w] = enc_i(rng[31:20], rs1, rng[19] ? 3'b110 : 3'b000, rd);
                end else if (kind < 12) begin
                    if (kind == 10) rom_mem[w] = enc_load(12'd4, rs1, 3'b010, rd);
                    else            rom_mem[w] = enc_store(12'd4, rs2, rs1, 3'b010);
                end else if (kind < 15) begin
                    rng = next_rng(rng);
                    tw  = int'(rng[7:0]) % 254;
                    if (tw == w + 1) tw = (tw + 2) % 254;
                    off_b = (tw - w) * 4;
                    rom_mem[w]    = enc_b(13'(off_b), rs2, rs1, rng[8] ? 3'b001 : 3'b000);
                    rom_target[w] = 32'(tw * 4);
                end else begin
                    rng = next_rng(rng);
                    tw  = int'(rng[7:0]) % 254;
                    off_b = (tw - w) * 4;
                    rom_mem[w]    = enc_jal(21'(off_b), rd);
                    rom_target[w] = 32'(tw * 4);
                    rom_is_jal[w] = 1'b1;
                end
            end
            rom_mem[254]    = enc_jal(-21'sd1016, 5'd0);
            rom_target[254] = 32'h0;
            rom_is_jal[254] = 1'b1;
            rom_mem[255]    = enc_jal(-21'sd1020, 5'd0);
            rom_target[255] = 32'h0;
            rom_is_jal[255] = 1'b1;

            do_reset();

            for (int cyc = 0; cyc < 5000; cyc++) begin
                logic        will_retire;
                rob_tag_t    retire_tag_sampled;
                int          unres_idxs[$];
                int          uncomp_idxs[$];
                int          old_size;
                logic        do_resolve;
                int          res_idx;
                logic        res_mispred;
                logic [31:0] res_pc;
                int          comp0_idx, comp1_idx;
                int          accept_n;

                @(negedge clk);
                idle_backend();
                unres_idxs.delete();
                uncomp_idxs.delete();
                rng = next_rng(rng);

                will_retire        = be_if.retire_valid;
                retire_tag_sampled = be_if.retire_tag;
                old_size           = inflight.size();

                for (int i = 0; i < old_size; i++) begin
                    if (!inflight[i].resolved)  unres_idxs.push_back(i);
                    if (!inflight[i].completed) uncomp_idxs.push_back(i);
                end

                do_resolve  = 1'b0;
                res_idx     = -1;
                res_mispred = 1'b0;
                res_pc      = 32'd0;
                comp0_idx   = -1;
                comp1_idx   = -1;
                accept_n    = 0;

                if (unres_idxs.size() > 0 && (unres_idxs.size() >= 3 || (rng[3:0] < 4'd5))) begin
                    int pick;
                    do_resolve = 1'b1;
                    rng        = next_rng(rng);
                    pick       = int'(rng[7:0]) % unres_idxs.size();
                    res_idx    = unres_idxs[pick];

                    if (inflight[res_idx].is_jal) begin
                        res_pc = inflight[res_idx].target_pc;
                    end else begin
                        res_pc = rng[8] ? inflight[res_idx].target_pc : (inflight[res_idx].pc + 32'd4);
                    end
                    res_mispred = (res_pc !== inflight[res_idx].pred_next_pc);

                    be_if.branch_resolve_valid = 1'b1;
                    be_if.branch_mispredict    = res_mispred;
                    be_if.branch_result_tag    = inflight[res_idx].rob_tag;
                    be_if.branch_result_pc     = res_pc;
                    st_resolves++;
                    if (res_mispred) begin
                        st_mispredicts++;
                        if (will_retire) st_sim_ret_misp++;
                    end
                end else if (be_if.dispatch_count > 0) begin
                    int req;
                    req = int'(rng[5:4]) % 3;
                    if (req > int'(be_if.dispatch_count)) req = int'(be_if.dispatch_count);
                    accept_n = req;
                    be_if.dispatch_accept_count = lane_count_t'(accept_n);

                    for (int k = 0; k < accept_n; k++) begin
                        renamed_uop_t u;
                        sb_entry_t    e;
                        int           widx;
                        u    = (k == 0) ? be_if.dispatch_bundle.lane0 : be_if.dispatch_bundle.lane1;
                        widx = int'(u.decoded.pc[11:2]);

                        if (u.decoded.pc !== exp_pc) begin
                            $display("FAIL ST-01 [cyc=%0d] PC mismatch: got %08h exp %08h",
                                     cyc, u.decoded.pc, exp_pc);
                            errors++;
                        end

                        e.rob_tag      = u.rob_tag;
                        e.pc           = u.decoded.pc;
                        e.pred_next_pc = u.decoded.predicted_next_pc;
                        e.target_pc    = (widx < ROM_WORDS) ? rom_target[widx] : (u.decoded.pc + 32'd4);
                        e.is_cf        = is_control_flow(u.decoded);
                        e.is_jal       = (widx < ROM_WORDS) ? rom_is_jal[widx] : 1'b0;
                        e.completed    = 1'b0;
                        e.resolved     = !e.is_cf;
                        inflight.push_back(e);

                        exp_pc = e.is_cf ? e.pred_next_pc : (e.pc + 32'd4);
                        st_dispatched++;
                    end
                end

                begin
                    int eligible[$];
                    eligible.delete();
                    for (int i = 0; i < uncomp_idxs.size(); i++) begin
                        int idx = uncomp_idxs[i];
                        if (!(do_resolve && res_mispred && idx > res_idx)) begin
                            eligible.push_back(idx);
                        end
                    end
                    rng = next_rng(rng);
                    if (eligible.size() >= 1 && rng[0]) begin
                        int p0;
                        p0 = int'(rng[15:8]) % eligible.size();
                        comp0_idx = eligible[p0];
                        be_if.completion_valid_0   = 1'b1;
                        be_if.completion_0.rob_tag = inflight[comp0_idx].rob_tag;

                        if (eligible.size() >= 2 && rng[1]) begin
                            int p1;
                            p1 = int'(rng[23:16]) % eligible.size();
                            if (p1 == p0) p1 = (p0 + 1) % eligible.size();
                            comp1_idx = eligible[p1];
                            be_if.completion_valid_1   = 1'b1;
                            be_if.completion_1.rob_tag = inflight[comp1_idx].rob_tag;
                        end
                    end
                end

                @(posedge clk);

                if (comp0_idx >= 0) inflight[comp0_idx].completed = 1'b1;
                if (comp1_idx >= 0) inflight[comp1_idx].completed = 1'b1;

                if (do_resolve) begin
                    inflight[res_idx].resolved = 1'b1;
                    if (res_mispred) begin
                        while (inflight.size() > res_idx + 1) void'(inflight.pop_back());
                        exp_pc = res_pc;
                    end
                end

                if (will_retire) begin
                    if (inflight.size() == 0 || inflight[0].rob_tag !== retire_tag_sampled) begin
                        $display("FAIL ST-01 [cyc=%0d] Retire mismatch: got %0h", cyc, retire_tag_sampled);
                        errors++;
                    end else begin
                        void'(inflight.pop_front());
                        st_retired++;
                    end
                end

                if (errors > errs_before + 10) break;
            end

            check_cond(st_retired > 1000, "ST-01 expected >1000 retired instructions in 5000 cycles");

            if (errors == errs_before)
                $display("  ok   ST-01 (5000 cycles: dispatched=%0d, retired=%0d, branches=%0d, mispreds=%0d, sim_ret_misp=%0d)",
                         st_dispatched, st_retired, st_resolves, st_mispredicts, st_sim_ret_misp);
        end

        $display("  info BPU stats: branches=%0d mispredicts=%0d", stat_branches, stat_mispredicts);
        $display("");
        if (errors == 0) $display("FRONTEND PASS (0 errors)");
        else             $display("FRONTEND FAIL (%0d errors)", errors);
        $finish;
    end

`ifdef TRACE
    initial begin
        $dumpfile("tb_frontend.vcd");
        $dumpvars(0, tb_frontend);
    end
`endif
    
endmodule
