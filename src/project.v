`default_nettype none

module tt_um_lmdp0411_motor_ctrl (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    wire [6:0] seg_w;
    wire [5:0] an_w;

    assign uio_oe  = 8'b1111_1000;
    assign uo_out  = {an_w[0], seg_w};
    assign uio_out = {an_w[5:1], 3'b000};

    wire _unused = &{ena, uio_in[7:3], 1'b0};

    top #(
        .CICLOS_VENTANA (32'd10_000_000),
        .CICLOS_DIGITO  (32'd9_000)
    ) u_motor_top (
        .clk   (clk),
        .rst   (~rst_n),
        .enc_a (uio_in[0]),
        .enc_b (uio_in[1]),
        .modo  (uio_in[2]),
        .ppr   (ui_in[7:0]),
        .seg   (seg_w),
        .an    (an_w)
    );

endmodule


module top #(
    parameter logic [31:0] CICLOS_VENTANA = 32'd10_000_000,
    parameter logic [31:0] CICLOS_DIGITO  = 32'd9_000
)(
    input  logic       clk,
    input  logic       rst,
    input  logic       enc_a,
    input  logic       enc_b,
    input  logic       modo,
    input  logic [7:0] ppr,
    output logic [6:0] seg,
    output logic [5:0] an
);

    logic        step_en;
    logic        dir;
    logic [9:0]  flancos_mod;
    logic        dist_neg;
    logic [19:0] bcd_out;
    logic        signo_out;

    detector_flancos_4x u_decod (
        .clk     (clk),
        .rst     (rst),
        .enc_a   (enc_a),
        .enc_b   (enc_b),
        .step_en (step_en),
        .dir     (dir)
    );

    contador_mod_4ppr u_cont (
        .clk         (clk),
        .rst         (rst),
        .step_en     (step_en),
        .dir         (dir),
        .ppr         (ppr),
        .flancos_mod (flancos_mod),
        .dist_neg    (dist_neg)
    );

    calculador_vel_bcd #(
        .CICLOS_VENTANA (CICLOS_VENTANA)
    ) u_calc (
        .clk         (clk),
        .rst         (rst),
        .step_en     (step_en),
        .modo        (modo),
        .ppr         (ppr),
        .flancos_mod (flancos_mod),
        .dist_neg    (dist_neg),
        .bcd_out     (bcd_out),
        .signo_out   (signo_out)
    );

    display_7seg #(
        .CICLOS_DIGITO (CICLOS_DIGITO)
    ) u_disp (
        .clk     (clk),
        .rst     (rst),
        .bcd_in  (bcd_out),
        .sign_in (signo_out),
        .seg     (seg),
        .an      (an)
    );

endmodule


module detector_flancos_4x (
    input  logic clk,
    input  logic rst,
    input  logic enc_a,
    input  logic enc_b,
    output logic step_en,
    output logic dir
);

    logic [1:0] sync_a, sync_b;
    logic       prev_a, prev_b;

    always_ff @(posedge clk) begin
        if (rst) begin
            sync_a <= 2'b00;
            sync_b <= 2'b00;
            prev_a <= 1'b0;
            prev_b <= 1'b0;
        end else begin
            sync_a <= {sync_a[0], enc_a};
            sync_b <= {sync_b[0], enc_b};
            prev_a <= sync_a[1];
            prev_b <= sync_b[1];
        end
    end

    always_comb begin
        step_en = 1'b0;
        dir     = 1'b0;
        case ({prev_a, prev_b, sync_a[1], sync_b[1]})
            4'b00_10, 4'b10_11, 4'b11_01, 4'b01_00: begin
                step_en = 1'b1;
                dir     = 1'b1;
            end
            4'b00_01, 4'b01_11, 4'b11_10, 4'b10_00: begin
                step_en = 1'b1;
                dir     = 1'b0;
            end
            default: begin
                step_en = 1'b0;
                dir     = 1'b0;
            end
        endcase
    end

endmodule


module contador_mod_4ppr (
    input  logic       clk,
    input  logic       rst,
    input  logic       step_en,
    input  logic       dir,
    input  logic [7:0] ppr,
    output logic [9:0] flancos_mod,
    output logic       dist_neg
);

    wire [9:0] max_flancos = {ppr, 2'd0};

    always_ff @(posedge clk) begin
        if (rst || (ppr == 8'd0)) begin
            flancos_mod <= 10'd0;
            dist_neg    <= 1'b0;
        end else if (step_en) begin
            if (flancos_mod == 10'd0) begin
                flancos_mod <= 10'd1;
                dist_neg    <= ~dir;
            end else if (dir == ~dist_neg) begin
                if (flancos_mod + 10'd1 >= max_flancos)
                    flancos_mod <= 10'd0;
                else
                    flancos_mod <= flancos_mod + 10'd1;
            end else begin
                if (flancos_mod == 10'd1) begin
                    flancos_mod <= 10'd0;
                    dist_neg    <= 1'b0;
                end else begin
                    flancos_mod <= flancos_mod - 10'd1;
                end
            end
        end
    end

endmodule


module calculador_vel_bcd #(
    parameter logic [31:0] CICLOS_VENTANA = 32'd10_000_000
)(
    input  logic        clk,
    input  logic        rst,
    input  logic        step_en,
    input  logic        modo,
    input  logic [7:0]  ppr,
    input  logic [9:0]  flancos_mod,
    input  logic        dist_neg,
    output logic [19:0] bcd_out,
    output logic        signo_out
);

    logic [23:0] cnt_tiempo;
    logic [12:0] pulsos_ventana;
    logic        modo_prev;

    logic [2:0]  fase;        // 0: inactivo, 1: div PPR, 2..6: div 10 (dígitos 0..4)
    logic        div_is_vel;
    logic [4:0]  div_bit;
    logic [7:0]  div_rem;
    logic [16:0] div_quo;
    logic [19:0] bcd_work;
    logic        sign_work;

    wire  [7:0]  divisor  = (fase == 3'd1) ? ppr : 8'd10;
    wire  [8:0]  rem_next = {div_rem, div_quo[16]};
    wire         ge_div   = (rem_next >= {1'b0, divisor});
    wire  [7:0]  rem_step = ge_div ? (rem_next[7:0] - divisor) : rem_next[7:0];
    wire  [16:0] quo_step = {div_quo[15:0], ge_div};

    wire  [16:0] prod_15  = ({4'd0, pulsos_ventana} << 4) - {4'd0, pulsos_ventana};
    wire  [16:0] prod_90  = ({7'd0, flancos_mod} << 6) + ({7'd0, flancos_mod} << 4) +
                            ({7'd0, flancos_mod} << 3) + ({7'd0, flancos_mod} << 1);

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo     <= 24'd0;
            pulsos_ventana <= 13'd0;
            modo_prev      <= 1'b0;
            fase           <= 3'd0;
            div_is_vel     <= 1'b0;
            div_bit        <= 5'd0;
            div_rem        <= 8'd0;
            div_quo        <= 17'd0;
            bcd_work       <= 20'd0;
            sign_work      <= 1'b0;
            bcd_out        <= 20'd0;
            signo_out      <= 1'b0;
        end else begin
            modo_prev <= modo;

            if (modo != modo_prev) begin
                bcd_out   <= 20'd0;
                signo_out <= 1'b0;
            end

            if (cnt_tiempo == CICLOS_VENTANA[23:0] - 24'd1) begin
                cnt_tiempo     <= 24'd0;
                pulsos_ventana <= step_en ? 13'd1 : 13'd0;

                if (ppr == 8'd0) begin
                    bcd_out   <= 20'd0;
                    signo_out <= 1'b0;
                end else if (modo == 1'b0) begin
                    fase       <= 3'd1;
                    div_is_vel <= 1'b1;
                    div_quo    <= prod_15;
                    div_rem    <= 8'd0;
                    div_bit    <= 5'd16;
                end
            end else begin
                cnt_tiempo <= cnt_tiempo + 24'd1;
                if (step_en && (pulsos_ventana != 13'h1FFF))
                    pulsos_ventana <= pulsos_ventana + 13'd1;

                if ((fase == 3'd0) && (modo == 1'b1)) begin
                    if (ppr == 8'd0) begin
                        bcd_out   <= 20'd0;
                        signo_out <= 1'b0;
                    end else begin
                        fase       <= 3'd1;
                        div_is_vel <= 1'b0;
                        div_quo    <= prod_90;
                        div_rem    <= 8'd0;
                        div_bit    <= 5'd16;
                    end
                end
            end

            if (fase != 3'd0) begin
                if (div_bit != 5'd0) begin
                    div_rem <= rem_step;
                    div_quo <= quo_step;
                    div_bit <= div_bit - 5'd1;
                end else begin
                    // Fin de los 17 bits de la fase actual
                    div_rem <= 8'd0;
                    div_bit <= 5'd16;

                    if (fase == 3'd1) begin
                        // Terminó división entre PPR; preparar extracción de 5 dígitos BCD
                        if (div_is_vel) begin
                            div_quo   <= quo_step;
                            sign_work <= 1'b0;
                        end else begin
                            div_quo   <= {8'd0, quo_step[8:0]};
                            sign_work <= dist_neg && (quo_step[8:0] != 9'd0);
                        end
                        fase <= 3'd2;
                    end else begin
                        // Guardar dígito BCD (rem_step[3:0]) desplazando hacia la derecha
                        div_quo <= quo_step;
                        if (fase == 3'd6) begin
                            fase <= 3'd0;
                            if (div_is_vel == (modo == 1'b0)) begin
                                bcd_out   <= {rem_step[3:0], bcd_work[19:4]};
                                signo_out <= sign_work;
                            end
                        end else begin
                            bcd_work <= {rem_step[3:0], bcd_work[19:4]};
                            fase     <= fase + 3'd1;
                        end
                    end
                end
            end
        end
    end

endmodule


module display_7seg #(
    parameter logic [31:0] CICLOS_DIGITO = 32'd9_000
)(
    input  logic        clk,
    input  logic        rst,
    input  logic [19:0] bcd_in,
    input  logic        sign_in,
    output logic [6:0]  seg,
    output logic [5:0]  an
);

    logic [13:0] cnt_tiempo;
    logic [2:0]  digit_sel;
    logic [3:0]  current_bcd;

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo <= 14'd0;
            digit_sel  <= 3'd0;
        end else if (cnt_tiempo == CICLOS_DIGITO[13:0] - 14'd1) begin
            cnt_tiempo <= 14'd0;
            digit_sel  <= (digit_sel == 3'd5) ? 3'd0 : (digit_sel + 3'd1);
        end else begin
            cnt_tiempo <= cnt_tiempo + 14'd1;
        end
    end

    always_comb begin
        case (digit_sel)
            3'd0: begin an = 6'b11_1110; current_bcd = bcd_in[3:0];   end
            3'd1: begin an = 6'b11_1101; current_bcd = bcd_in[7:4];   end
            3'd2: begin an = 6'b11_1011; current_bcd = bcd_in[11:8];  end
            3'd3: begin an = 6'b11_0111; current_bcd = bcd_in[15:12]; end
            3'd4: begin an = 6'b10_1111; current_bcd = bcd_in[19:16]; end
            default: begin an = 6'b01_1111; current_bcd = sign_in ? 4'hE : 4'hF; end
        endcase
    end

    always_comb begin
        case (current_bcd)
            4'd0:    seg = 7'b0000001;
            4'd1:    seg = 7'b1001111;
            4'd2:    seg = 7'b0010010;
            4'd3:    seg = 7'b0000110;
            4'd4:    seg = 7'b1001100;
            4'd5:    seg = 7'b0100100;
            4'd6:    seg = 7'b0100000;
            4'd7:    seg = 7'b0001111;
            4'd8:    seg = 7'b0000000;
            4'd9:    seg = 7'b0000100;
            4'hE:    seg = 7'b1111110;
            default: seg = 7'b1111111;
        endcase
    end

endmodule
