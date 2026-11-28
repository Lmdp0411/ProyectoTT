`default_nettype none

// ============================================================================
// WRAPPER OFICIAL DE TINY TAPEOUT (tt_um_lmdp0411_motor_ctrl)
// ============================================================================
module tt_um_lmdp0411_motor_ctrl (
    input  wire [7:0] ui_in,    // Entradas dedicadas: ppr[7:0]
    output wire [7:0] uo_out,   // Salidas dedicadas: {an[0], seg[6:0]}
    input  wire [7:0] uio_in,   // Bidireccional (entrada): {5'b0, modo, enc_b, enc_a}
    output wire [7:0] uio_out,  // Bidireccional (salida): {an[5:1], 3'b000}
    output wire [7:0] uio_oe,   // Dirección (1=salida, 0=entrada)
    input  wire       ena,      // Habilitación del diseño
    input  wire       clk,      // Reloj maestro de 10 MHz
    input  wire       rst_n     // Reset activo en bajo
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


// ============================================================================
// 1. MÓDULO DE INTEGRACIÓN PRINCIPAL (Divisor Compartido + Contador Módulo)
// ============================================================================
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

    logic [16:0] mag_bcd_in;
    logic        sign_bcd_in;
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

    calculador_vel_dist #(
        .CICLOS_VENTANA (CICLOS_VENTANA)
    ) u_calc (
        .clk         (clk),
        .rst         (rst),
        .step_en     (step_en),
        .modo        (modo),
        .ppr         (ppr),
        .flancos_mod (flancos_mod),
        .dist_neg    (dist_neg),
        .mag_out     (mag_bcd_in),
        .sign_out    (sign_bcd_in)
    );

    bin_bcd_17 u_bcd (
        .clk       (clk),
        .rst       (rst),
        .mag_in    (mag_bcd_in),
        .sign_in   (sign_bcd_in),
        .num_out   (bcd_out),
        .signo_out (signo_out)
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


// ============================================================================
// 2. DECODIFICADOR EN CUADRATURA 4X
// ============================================================================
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


// ============================================================================
// 3. CONTADOR MÓDULO (4 * PPR) CON SIGNO DE POSICIÓN (ELIMINA DIVISOR DE MÓDULO)
// ============================================================================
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
                // Avanzando en el mismo sentido respecto al origen
                if (flancos_mod + 10'd1 >= max_flancos)
                    flancos_mod <= 10'd0;
                else
                    flancos_mod <= flancos_mod + 10'd1;
            end else begin
                // Regresando hacia el origen (0°)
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


// ============================================================================
// 4. CALCULADOR UNIFICADO DE VELOCIDAD (RPM) Y ÁNGULO (GRADOS) - 1 DIVISOR
// ============================================================================
module calculador_vel_dist #(
    parameter logic [31:0] CICLOS_VENTANA = 32'd10_000_000
)(
    input  logic        clk,
    input  logic        rst,
    input  logic        step_en,
    input  logic        modo,
    input  logic [7:0]  ppr,
    input  logic [9:0]  flancos_mod,
    input  logic        dist_neg,
    output logic [16:0] mag_out,
    output logic        sign_out
);

    logic [23:0] cnt_tiempo;
    logic [17:0] pulsos_ventana;
    logic [16:0] vel_lat;

    // Divisor secuencial único de 22 bits compartido
    logic        div_busy;
    logic        div_is_vel;
    logic [4:0]  div_bit;
    logic [7:0]  div_rem;
    logic [21:0] div_quo;
    logic [7:0]  div_den;
    logic        div_sign_lat;

    wire  [8:0]  rem_next = {div_rem, div_quo[21]};
    wire  [16:0] prod_90  = ({7'd0, flancos_mod} << 6) + ({7'd0, flancos_mod} << 4) +
                            ({7'd0, flancos_mod} << 3) + ({7'd0, flancos_mod} << 1);

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo     <= 24'd0;
            pulsos_ventana <= 18'd0;
            vel_lat        <= 17'd0;
            div_busy       <= 1'b0;
            div_is_vel     <= 1'b0;
            div_bit        <= 5'd0;
            div_rem        <= 8'd0;
            div_quo        <= 22'd0;
            div_den        <= 8'd0;
            div_sign_lat   <= 1'b0;
            mag_out        <= 17'd0;
            sign_out       <= 1'b0;
        end else begin
            // Ventana de tiempo continua para RPM
            if (cnt_tiempo == CICLOS_VENTANA[23:0] - 24'd1) begin
                cnt_tiempo     <= 24'd0;
                pulsos_ventana <= step_en ? 18'd1 : 18'd0;

                if (ppr == 8'd0) begin
                    vel_lat <= 17'd0;
                end else begin
                    // Prioridad al cierre de ventana de velocidad: (pulsos * 15) / ppr
                    div_quo      <= ({4'd0, pulsos_ventana} << 4) - {4'd0, pulsos_ventana};
                    div_rem      <= 8'd0;
                    div_den      <= ppr;
                    div_bit      <= 5'd21;
                    div_is_vel   <= 1'b1;
                    div_sign_lat <= 1'b0;
                    div_busy     <= 1'b1;
                end
            end else begin
                cnt_tiempo <= cnt_tiempo + 24'd1;
                if (step_en)
                    pulsos_ventana <= pulsos_ventana + 18'd1;

                // Si el divisor está libre y estamos en modo ángulo, calcular (flancos_mod * 90) / ppr
                if (!div_busy) begin
                    if (ppr == 8'd0) begin
                        mag_out  <= 17'd0;
                        sign_out <= 1'b0;
                    end else if (modo == 1'b0) begin
                        mag_out  <= vel_lat;
                        sign_out <= 1'b0;
                    end else begin
                        div_quo      <= {5'd0, prod_90};
                        div_rem      <= 8'd0;
                        div_den      <= ppr;
                        div_bit      <= 5'd21;
                        div_is_vel   <= 1'b0;
                        div_sign_lat <= dist_neg;
                        div_busy     <= 1'b1;
                    end
                end
            end

            // Motor de división secuencial (22 ciclos)
            if (div_busy) begin
                if (rem_next >= {1'b0, div_den}) begin
                    div_rem <= rem_next[7:0] - div_den;
                    div_quo <= {div_quo[20:0], 1'b1};
                end else begin
                    div_rem <= rem_next[7:0];
                    div_quo <= {div_quo[20:0], 1'b0};
                end

                if (div_bit == 5'd0) begin
                    div_busy <= 1'b0;
                    if (div_is_vel) begin
                        vel_lat <= (div_quo[20:0] > 21'd99999) ? 17'd99999 :
                                   (rem_next >= {1'b0, div_den}) ? {div_quo[15:0], 1'b1} : {div_quo[15:0], 1'b0};
                        if (modo == 1'b0) begin
                            mag_out  <= (div_quo[20:0] > 21'd99999) ? 17'd99999 :
                                        (rem_next >= {1'b0, div_den}) ? {div_quo[15:0], 1'b1} : {div_quo[15:0], 1'b0};
                            sign_out <= 1'b0;
                        end
                    end else if (modo == 1'b1) begin
                        mag_out  <= (rem_next >= {1'b0, div_den}) ? {8'd0, div_quo[7:0], 1'b1} : {8'd0, div_quo[7:0], 1'b0};
                        sign_out <= div_sign_lat && (((rem_next >= {1'b0, div_den}) ? {div_quo[7:0], 1'b1} : {div_quo[7:0], 1'b0}) != 9'd0);
                    end
                end else begin
                    div_bit <= div_bit - 5'd1;
                end
            end
        end
    end

endmodule


// ============================================================================
// 5. CONVERTIDOR BINARIO A BCD DE 5 DÍGITOS (DOUBLE DABBLE 17 BITS COMPACTO)
// ============================================================================
module bin_bcd_17 (
    input  logic        clk,
    input  logic        rst,
    input  logic [16:0] mag_in,
    input  logic        sign_in,
    output logic [19:0] num_out,
    output logic        signo_out
);

    logic        busy;
    logic [4:0]  indice;
    logic [16:0] binario;
    logic [19:0] decimal;
    logic [19:0] decimal_adj;
    logic        signo;

    always_comb begin
        for (int i = 0; i < 5; i++) begin
            if (decimal[i*4 +: 4] >= 4'd5)
                decimal_adj[i*4 +: 4] = decimal[i*4 +: 4] + 4'd3;
            else
                decimal_adj[i*4 +: 4] = decimal[i*4 +: 4];
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            busy      <= 1'b0;
            indice    <= 5'd0;
            binario   <= 17'd0;
            decimal   <= 20'd0;
            signo     <= 1'b0;
            num_out   <= 20'd0;
            signo_out <= 1'b0;
        end else if (!busy) begin
            binario <= mag_in;
            signo   <= sign_in;
            decimal <= 20'd0;
            indice  <= 5'd16;
            busy    <= 1'b1;
        end else begin
            {decimal, binario} <= {decimal_adj, binario} << 1;
            if (indice == 5'd0) begin
                num_out   <= {decimal_adj[18:0], binario[16]};
                signo_out <= signo;
                busy      <= 1'b0;
            end else begin
                indice <= indice - 5'd1;
            end
        end
    end

endmodule


// ============================================================================
// 6. CONTROLADOR MULTIPLEXADO DE 6 DISPLAYS (14 BITS REFRESCO)
// ============================================================================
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
        an          = 6'b11_1111;
        current_bcd = 4'hF;

        if (digit_sel < 3'd5) begin
            an[digit_sel] = 1'b0;
            current_bcd   = bcd_in[digit_sel*4 +: 4];
        end else begin
            an[5]       = 1'b0;
            current_bcd = sign_in ? 4'hE : 4'hF;
        end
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
