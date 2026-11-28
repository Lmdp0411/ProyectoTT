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

    // uio[7:3] = salidas (1) para an[5:1]; uio[2:0] = entradas (0) para modo, enc_b, enc_a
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
// 1. MÓDULO DE INTEGRACIÓN PRINCIPAL (top - 24 pines de usuario)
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
    logic        [31:0] vel_out;
    logic        [31:0] dist_mag;
    logic               dist_neg;

    logic signed [31:0] num_bcd_in;
    logic        [39:0] bcd_out;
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
        .count    (count),
        .ppr      (ppr),
        .dist_mag (dist_mag),
        .dist_neg (dist_neg)
    );

    assign num_bcd_in = (modo == 1'b0) ? signed'({1'b0, vel_out[30:0]}) :
                        (dist_neg)     ? -signed'({1'b0, dist_mag[30:0]}) :
                                         signed'({1'b0, dist_mag[30:0]});

    bin_bcd_32 u_bcd (
        .clk       (clk),
        .rst       (rst),
        .num_in    (num_bcd_in),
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
// 4. MEDIDOR DE VELOCIDAD EN RPM (PPR DE 8 BITS)
// ============================================================================
module medidor_vel #(
    parameter logic [31:0] CICLOS_VENTANA = 32'd10_000_000
)(
    input  logic        clk,
    input  logic        rst,
    input  logic        step_en,
    input  logic [7:0]  ppr,
    output logic [31:0] vel_out
);

    logic [31:0] cnt_tiempo;
    logic [31:0] pulsos_ventana;
    logic [31:0] flancos_por_vuelta;

    assign flancos_por_vuelta = 32'd4 * {24'd0, ppr};

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo     <= 32'd0;
            pulsos_ventana <= 32'd0;
            vel_out        <= 32'd0;
        end else if (cnt_tiempo == CICLOS_VENTANA - 32'd1) begin
            cnt_tiempo <= 32'd0;
            if (ppr == 8'd0)
                vel_out <= 32'd0;
            else
                vel_out <= (pulsos_ventana * 32'd60) / flancos_por_vuelta;

            pulsos_ventana <= step_en ? 32'd1 : 32'd0;
        end else begin
            cnt_tiempo <= cnt_tiempo + 32'd1;
            if (step_en)
                pulsos_ventana <= pulsos_ventana + 32'd1;
        end
    end

endmodule


// ============================================================================
// 5. MEDIDOR DE POSICIÓN ANGULAR EN GRADOS (PPR DE 8 BITS)
// ============================================================================
module medidor_dist (
    input  logic signed [31:0] count,
    input  logic        [7:0]  ppr,
    output logic        [31:0] dist_mag,
    output logic               dist_neg
);

    logic        es_negativo;
    logic [31:0] abs_count;
    logic [31:0] grados;

    assign es_negativo = (count < 32'sd0);

    always_comb begin
        abs_count = es_negativo ? -count : count;

        if (ppr == 8'd0)
            grados = 32'd0;
        else
            grados = ((abs_count * 32'd90) / {24'd0, ppr}) % 360;

        dist_mag = grados;
        dist_neg = es_negativo && (dist_mag != 32'd0);
    end

endmodule


// ============================================================================
// 6. CONVERTIDOR BINARIO A BCD SECUENCIAL (DOUBLE DABBLE 32 BITS)
// ============================================================================
module bin_bcd_32 (
    input  logic               clk,
    input  logic               rst,
    input  logic signed [31:0] num_in,
    output logic        [39:0] num_out,
    output logic               signo_out
);

    logic        signo_num;
    logic [31:0] magnitud;

    assign signo_num = num_in[31];
    assign magnitud  = signo_num ? (~num_in + 32'd1) : num_in;

    typedef enum logic [1:0] {
        IDLE  = 2'b00,
        ADD_3 = 2'b01,
        SHIFT = 2'b10,
        DONE  = 2'b11
    } state_t;

    state_t      state;
    logic [5:0]  indice;
    logic [31:0] binario;
    logic [39:0] decimal;
    logic [39:0] decimal_mod;
    logic        signo;

    always_comb begin
        for (int i = 0; i < 10; i++) begin
            if (decimal[i*4 +: 4] >= 4'd5)
                decimal_mod[i*4 +: 4] = decimal[i*4 +: 4] + 4'd3;
            else
                decimal_mod[i*4 +: 4] = decimal[i*4 +: 4];
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state     <= IDLE;
            indice    <= 6'd0;
            binario   <= 32'd0;
            decimal   <= 40'd0;
            signo     <= 1'b0;
            num_out   <= 40'd0;
            signo_out <= 1'b0;
        end else begin
            case (state)
                IDLE: begin
                    binario <= magnitud;
                    signo   <= signo_num;
                    decimal <= 40'd0;
                    indice  <= 6'd0;
                    state   <= ADD_3;
                end
                ADD_3: begin
                    decimal <= decimal_mod;
                    state   <= SHIFT;
                end
                SHIFT: begin
                    {decimal, binario} <= {decimal, binario} << 1;
                    if (indice == 6'd31)
                        state <= DONE;
                    else begin
                        indice <= indice + 6'd1;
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
    input  logic [39:0] bcd_in,
    input  logic        sign_in,
    output logic [6:0]  seg,
    output logic [5:0]  an
);

    logic [31:0] cnt_tiempo;
    logic [3:0]  digit_sel;
    logic [3:0]  current_bcd;

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_tiempo <= 32'd0;
            digit_sel  <= 4'd0;
        end else if (cnt_tiempo == CICLOS_DIGITO - 32'd1) begin
            cnt_tiempo <= 32'd0;
            digit_sel  <= (digit_sel == 4'd5) ? 4'd0 : (digit_sel + 4'd1);
        end else begin
            cnt_tiempo <= cnt_tiempo + 32'd1;
        end
    end

    always_comb begin
        an          = 6'b11_1111;
        current_bcd = 4'hF;

        if (digit_sel < 4'd5) begin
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
