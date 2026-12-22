`timescale 1ns/1ps

module tb_cd_sprott_b;
    reg               clk = 0;
    reg               rst = 0;
    reg               start = 0;
    reg               dir = 0;
    reg               sync_en = 0;
    reg signed [31:0] ix, iy, iz, ium;
    wire signed [31:0] ox, oy, oz;
    wire               odone;

    always #18.5 clk = ~clk; // ~27 МГц

    cd_sprott_b_step #(
        .SYNC_CHANNEL(1)
    ) dut (
        .iCLK     (clk),
        .iRST     (rst),
        .iSTART   (start),
        .iDIR     (dir),
        .iSYNC_EN (sync_en),
        .iHOLD_K     (1'b0),
        .iSYNC_CH    (2'd1),
        .iK_HOLD_Q24 (32'sd251658240),
        .iX       (ix),
        .iY       (iy),
        .iZ       (iz),
        .iUM      (ium),
        .oX       (ox),
        .oY       (oy),
        .oZ       (oz),
        .oDONE    (odone),
        .oBUSY    ()
    );

    integer fd, rc, idx, errors;
    reg               v_dir, v_sync;
    reg signed [31:0] v_x, v_y, v_z, v_um, v_nx, v_ny, v_nz;
    reg signed [31:0] x0, y0, z0;
    integer           dx, dy, dz;

    task run_step(
        input               t_dir,
        input               t_sync,
        input signed [31:0] t_x,
        input signed [31:0] t_y,
        input signed [31:0] t_z,
        input signed [31:0] t_um
    );
    begin
        @(negedge clk);
        dir     = t_dir;
        sync_en = t_sync;
        ix      = t_x;
        iy      = t_y;
        iz      = t_z;
        ium     = t_um;
        start   = 1'b1;
        @(negedge clk);
        start   = 1'b0;
        @(posedge odone);
        @(negedge clk);
    end
    endtask

    initial begin
        errors = 0;
        rst = 1'b0;
        repeat (5) @(negedge clk);
        rst = 1'b1;

        // 1. Битово-точная сверка с golden_cd.hex
        fd = $fopen("tb/golden_cd.hex", "r");
        if (fd == 0) begin
            $display("ERROR: cannot open tb/golden_cd.hex");
            $finish(1);
        end

        for (idx = 0; idx < 40; idx = idx + 1) begin
            rc = $fscanf(fd, "%x %x %x %x %x %x %x %x %x\n",
                         v_dir, v_sync, v_x, v_y, v_z, v_um, v_nx, v_ny, v_nz);
            if (rc != 9) begin
                $display("ERROR: fscanf failed at line %0d", idx);
                $finish(1);
            end

            run_step(v_dir, v_sync, v_x, v_y, v_z, v_um);

            if (ox !== v_nx || oy !== v_ny || oz !== v_nz) begin
                $display("MISMATCH at vec %0d: got (%0d, %0d, %0d), expected (%0d, %0d, %0d)",
                         idx, ox, oy, oz, v_nx, v_ny, v_nz);
                errors = errors + 1;
            end
        end
        $fclose(fd);

        if (errors == 0)
            $display("PASS [1/2]: Bit-exact match on all 40 golden vectors (0 LSB error)!");
        else begin
            $display("FAIL [1/2]: %0d mismatches!", errors);
            $finish(1);
        end

        // 2. Тест строгой обратимости: 400 Forward + 400 Backward (K=0)
        x0 = 32'sd1677722;  // 0.1
        y0 = -32'sd8388608; // -0.5
        z0 = 32'sd16777216; // 1.0
        ix = x0; iy = y0; iz = z0;

        for (idx = 0; idx < 400; idx = idx + 1) begin
            run_step(1'b0, 1'b0, ix, iy, iz, 32'sd0);
            ix = ox; iy = oy; iz = oz;
        end
        for (idx = 0; idx < 400; idx = idx + 1) begin
            run_step(1'b1, 1'b0, ix, iy, iz, 32'sd0);
            ix = ox; iy = oy; iz = oz;
        end

        dx = (ix > x0) ? (ix - x0) : (x0 - ix);
        dy = (iy > y0) ? (iy - y0) : (y0 - iy);
        dz = (iz > z0) ? (iz - z0) : (z0 - iz);
        $display("Reversibility 400+400 steps: dx=%0d LSB, dy=%0d LSB, dz=%0d LSB (Q8.24)", dx, dy, dz);

        if (dx < 16384 && dy < 16384 && dz < 16384) begin
            $display("PASS [2/2]: Reversibility error < 0.5 of 12-bit ADC LSB!");
            $finish(0);
        end else begin
            $display("FAIL [2/2]: Reversibility error too high!");
            $finish(1);
        end
    end
endmodule
