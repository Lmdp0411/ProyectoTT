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
// 1. MÓDULO DE INTEGRACIÓN PRINCIPAL (top - Optimizado para 1x1 Tile)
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

    logic               step_en;
    logic               dir;
    logic signed [31:0] count;
    logic        [19:0] vel_out;
    logic        [8:0]  dist_mag;
    logic               dist_neg;

    logic        [19:0] mag_bcd_in;
    logic               sign_bcd_in;
    logic        [19:0] bcd_out;
    logic               signo_out;

    detector_flancos_4x u_decod (
        .clk     (clk),
        .rst     (rst),
        .enc_a   (enc_a),
        .enc_b   (enc_b),
        .step_en (step_en),
        .dir     (dir)
    );

    contador_32b u_cont (
        .clk     (clk),
        .rst     (rst),
        .step_en (step_en),
        .dir     (dir),
        .count   (count)
    );

    medidor_vel #(
        .CICLOS_VENTANA (CICLOS_VENTANA)
    ) u_vel (
        .clk     (clk),
        .rst     (rst),
        .step_en (step_en),
        .ppr     (ppr),
        .vel_out (vel_out)
    );

    medidor_dist u_dist (
        .clk      (clk),
        .rst      (rst),
        .count    (count),
        .ppr      (ppr),
        .dist_mag (dist_mag),
        .dist_neg (dist_neg)
    );

    assign mag_bcd_in  = (modo == 1'b0) ? vel_out : {11'd0, dist_mag};
    assign sign_bcd_in = (modo == 1'b0) ? 1'b0    : dist_neg;

    bin_bcd_20 u_bcd (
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
    logic       curr_a, curr_b;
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

    assign curr_a = sync_a[1];
    assign curr_b = sync_b[1];

    always_comb begin
        step_en = 1'b0;
        dir     = 1'b0;

        case ({prev_a, prev_b, curr_a, curr_b})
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
// 3. CONTADOR BIDIRECCIONAL DE 32 BITS CON SIGNO
// ============================================================================
module contador_32b (
    input  logic               clk,
    input  logic               rst,
    input  logic               step_en,
    input  logic               dir,
    output logic signed [31:0] count
);

    always_ff @(posedge clk) begin
        if (rst) begin
            count <= 32'sd0;
        end else if (step_en) begin
            if (dir)
                count <= count + 32'sd1;
            else
                count <= count - 32'sd1;
        end
    end

endmodule


// ============================================================================
// 4. MEDIDOR DE VELOCIDAD EN RPM (DIVISIÓN SECUENCIAL LIGERA)
// ============================================================================
module medidor_vel #(
    parameter logic [31:0] CICLOS_VENTANA = 32'd10_000_000
)(
    input  logic        clk,
    input  logic        rst,
    input  logic        step_en,
    input  logic [7:0]  ppr,
    output logic [19:0] vel_out
);

    logic [23:0] cnt_tiempo;
    logic [23:0] pulsos_ventana;

    // Divisor secuencial de 28 bits: (pulsos * 15) / ppr  [equivale a (pulsos * 60) / (4 * ppr)]
    logic        div_busy;
    logic [4:0]  div_bit;
    logic [27:0] div_rem;
    logic [27:0] div_quo;
    logic [7:0]  div_den;

    wire  [27:0] rem_next = {div_rem[26:0], div_quo[27]};

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo     <= 24'd0;
            pulsos_ventana <= 24'd0;
            vel_out        <= 20'd0;
            div_busy       <= 1'b0;
            div_bit        <= 5'd0;
            div_rem        <= 28'd0;
            div_quo        <= 28'd0;
            div_den        <= 8'd0;
        end else begin
            // Temporizador de ventana de medición
            if (cnt_tiempo == CICLOS_VENTANA[23:0] - 24'd1) begin
                cnt_tiempo     <= 24'd0;
                pulsos_ventana <= step_en ? 24'd1 : 24'd0;

                if (ppr == 8'd0) begin
                    vel_out  <= 20'd0;
                    div_busy <= 1'b0;
                end else begin
                    // Inicia división secuencial: pulsos * 15 = (pulsos << 4) - pulsos
                    div_quo  <= ({4'd0, pulsos_ventana} << 4) - {4'd0, pulsos_ventana};
                    div_rem  <= 28'd0;
                    div_den  <= ppr;
                    div_bit  <= 5'd27;
                    div_busy <= 1'b1;
                end
            end else begin
                cnt_tiempo <= cnt_tiempo + 24'd1;
                if (step_en)
                    pulsos_ventana <= pulsos_ventana + 24'd1;
            end

            // Ejecución del divisor secuencial (1 bit por ciclo de reloj)
            if (div_busy) begin
                if (rem_next >= {20'd0, div_den}) begin
                    div_rem <= rem_next - {20'd0, div_den};
                    div_quo <= {div_quo[26:0], 1'b1};
                end else begin
                    div_rem <= rem_next;
                    div_quo <= {div_quo[26:0], 1'b0};
                end

                if (div_bit == 5'd0) begin
                    div_busy <= 1'b0;
                    vel_out  <= (div_quo[26:0] > 27'd99999) ? 20'd99999 :
                                (rem_next >= {20'd0, div_den}) ? {div_quo[18:0], 1'b1} : {div_quo[18:0], 1'b0};
                end else begin
                    div_bit <= div_bit - 5'd1;
                end
            end
        end
    end

endmodule


// ============================================================================
// 5. MEDIDOR DE POSICIÓN ANGULAR EN GRADOS (DIVISIÓN SECUENCIAL LIGERA)
// ============================================================================
module medidor_dist (
    input  logic               clk,
    input  logic               rst,
    input  logic signed [31:0] count,
    input  logic        [7:0]  ppr,
    output logic        [8:0]  dist_mag,
    output logic               dist_neg
);

    logic        es_negativo;
    logic [31:0] abs_count;
    logic [11:0] flancos_vuelta;
    logic [11:0] flancos_mod;

    // Reduce abs_count módulo (4 * ppr) restando o aprovechando el divisor secuencial
    // Como (abs_count * 90) / ppr mod 360 == ((abs_count mod (4*ppr)) * 90) / ppr:
    logic [1:0]  st;
    logic [5:0]  bit_idx;
    logic [31:0] rem32;
    logic [31:0] quo32;
    logic [18:0] prod_num;
    logic        sign_lat;

    wire [31:0] rem_shift = {rem32[30:0], quo32[31]};

    assign es_negativo    = count[31];
    assign abs_count      = es_negativo ? (~count + 32'd1) : count;
    assign flancos_vuelta = {2'd0, ppr, 2'd0}; // 4 * ppr (máximo 1020)

    always_ff @(posedge clk) begin
        if (rst) begin
            st       <= 2'd0;
            bit_idx  <= 6'd0;
            rem32    <= 32'd0;
            quo32    <= 32'd0;
            prod_num <= 19'd0;
            sign_lat <= 1'b0;
            dist_mag <= 9'd0;
            dist_neg <= 1'b0;
        end else begin
            case (st)
                // Fase 0: Carga abs_count para calcular abs_count % (4 * ppr)
                2'd0: begin
                    if (ppr == 8'd0) begin
                        dist_mag <= 9'd0;
                        dist_neg <= 1'b0;
                    end else begin
                        quo32    <= abs_count;
                        rem32    <= 32'd0;
                        sign_lat <= es_negativo;
                        bit_idx  <= 6'd31;
                        st       <= 2'd1;
                    end
                end

                // Fase 1: 32 ciclos -> obtiene residuo flancos_mod (< 1020)
                2'd1: begin
                    if (rem_shift >= {20'd0, flancos_vuelta}) begin
                        rem32 <= rem_shift - {20'd0, flancos_vuelta};
                        quo32 <= {quo32[30:0], 1'b1};
                    end else begin
                        rem32 <= rem_shift;
                        quo32 <= {quo32[30:0], 1'b0};
                    end

                    if (bit_idx == 6'd0) begin
                        flancos_mod = (rem_shift >= {20'd0, flancos_vuelta}) ?
                                      (rem_shift[11:0] - flancos_vuelta) : rem_shift[11:0];
                        // Multiplica flancos_mod * 90 = (flancos_mod * 64) + (flancos_mod * 16) + (flancos_mod * 8) + (flancos_mod * 2)
                        quo32   <= {13'd0, ({7'd0, flancos_mod} << 6) + ({7'd0, flancos_mod} << 4) +
                                           ({7'd0, flancos_mod} << 3) + ({7'd0, flancos_mod} << 1)};
                        rem32   <= 32'd0;
                        bit_idx <= 6'd18;
                        st      <= 2'd2;
                    end else begin
                        bit_idx <= bit_idx - 6'd1;
                    end
                end

                // Fase 2: 19 ciclos -> divide (flancos_mod * 90) / ppr -> grados [0..359]
                2'd2: begin
                    if (rem_shift >= {24'd0, ppr}) begin
                        rem32 <= rem_shift - {24'd0, ppr};
                        quo32 <= {quo32[30:0], 1'b1};
                    end else begin
                        rem32 <= rem_shift;
                        quo32 <= {quo32[30:0], 1'b0};
                    end

                    if (bit_idx == 6'd0) begin
                        dist_mag <= (rem_shift >= {24'd0, ppr}) ? {quo32[7:0], 1'b1} : {quo32[7:0], 1'b0};
                        dist_neg <= sign_lat && (((rem_shift >= {24'd0, ppr}) ? {quo32[7:0], 1'b1} : {quo32[7:0], 1'b0}) != 9'd0);
                        st       <= 2'd0;
                    end else begin
                        bit_idx <= bit_idx - 6'd1;
                    end
                end

                default: st <= 2'd0;
            endcase
        end
    end

    wire _unused_dist = &{prod_num, 1'b0};

endmodule


// ============================================================================
// 6. CONVERTIDOR BINARIO A BCD DE 5 DÍGITOS (DOUBLE DABBLE 20 BITS)
// ============================================================================
module bin_bcd_20 (
    input  logic        clk,
    input  logic        rst,
    input  logic [19:0] mag_in,
    input  logic        sign_in,
    output logic [19:0] num_out,
    output logic        signo_out
);

    typedef enum logic [1:0] {
        IDLE  = 2'b00,
        ADD_3 = 2'b01,
        SHIFT = 2'b10,
        DONE  = 2'b11
    } state_t;

    state_t      state;
    logic [4:0]  indice;
    logic [19:0] binario;
    logic [19:0] decimal;
    logic [19:0] decimal_mod;
    logic        signo;

    always_comb begin
        for (int i = 0; i < 5; i++) begin
            if (decimal[i*4 +: 4] >= 4'd5)
                decimal_mod[i*4 +: 4] = decimal[i*4 +: 4] + 4'd3;
            else
                decimal_mod[i*4 +: 4] = decimal[i*4 +: 4];
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state     <= IDLE;
            indice    <= 5'd0;
            binario   <= 20'd0;
            decimal   <= 20'd0;
            signo     <= 1'b0;
            num_out   <= 20'd0;
            signo_out <= 1'b0;
        end else begin
            case (state)
                IDLE: begin
                    binario <= mag_in;
                    signo   <= sign_in;
                    decimal <= 20'd0;
                    indice  <= 5'd0;
                    state   <= ADD_3;
                end
                ADD_3: begin
                    decimal <= decimal_mod;
                    state   <= SHIFT;
                end
                SHIFT: begin
                    {decimal, binario} <= {decimal, binario} << 1;
                    if (indice == 5'd19)
                        state <= DONE;
                    else begin
                        indice <= indice + 5'd1;
                        state  <= ADD_3;
                    end
                end
                DONE: begin
                    num_out   <= decimal;
                    signo_out <= signo;
                    state     <= IDLE;
                end
            endcase
        end
    end

endmodule


// ============================================================================
// 7. CONTROLADOR MULTIPLEXADO DE 6 DISPLAYS (5 DÍGITOS + 1 SIGNO)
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

    logic [15:0] cnt_tiempo;
    logic [2:0]  digit_sel;
    logic [3:0]  current_bcd;

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo <= 16'd0;
            digit_sel  <= 3'd0;
        end else if (cnt_tiempo == CICLOS_DIGITO[15:0] - 16'd1) begin
            cnt_tiempo <= 16'd0;
            digit_sel  <= (digit_sel == 3'd5) ? 3'd0 : (digit_sel + 3'd1);
        end else begin
            cnt_tiempo <= cnt_tiempo + 16'd1;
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
