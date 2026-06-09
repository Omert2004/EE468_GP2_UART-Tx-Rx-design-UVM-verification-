`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 06/08/2026 11:54:20 PM
// Design Name: RX Entity
// Module Name: UARTwECrx
// Project Name: EE468_GP2_S034085
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

module UARTwECrx (
    input  wire       clk,
    input  wire       rst,
    input  wire       vld,       
    input  wire       rdy,       
    input  wire       in,        
    output wire [7:0] dataFrame,
    output wire       errorDetected,
    output wire       errorCorrected
);

    //STATES
    localparam STATE_IDLE   = 3'd0;
    localparam STATE_START  = 3'd1;
    localparam STATE_DATA   = 3'd2;
    localparam STATE_PARITY = 3'd3;
    localparam STATE_STOP   = 3'd4;
    
    // --- Timing Constants ---
    localparam BAUD_INC = 17'd6040; // Derived for 921,600 baud @ 10 MHz

    // --- Registers ---
    reg [2:0]  state,       stateNxt;
    reg [16:0] baud_acc,    baud_accNxt;
    reg [3:0]  bit_idx,     bit_idxNxt;
    
    reg [8:0]  d_reg,       d_regNxt;
    reg [5:0]  p_reg,       p_regNxt;
    
    reg [7:0]  data_out,    data_outNxt;
    reg        err_det,     err_detNxt;
    reg        err_cor,     err_corNxt;
    
    // Edge Detection for Start Bit
    reg in_d1, in_d1Nxt;
    reg in_d2, in_d2Nxt;

    assign dataFrame      = data_out;
    assign errorDetected  = err_det;
    assign errorCorrected = err_cor;

    always @(posedge clk) begin
        if (rst) begin
            state     <= #1 STATE_IDLE;
            baud_acc  <= #1 17'd0;
            bit_idx   <= #1 4'd0;
            d_reg     <= #1 9'd0;
            p_reg     <= #1 6'd0;
            data_out  <= #1 8'd0;
            err_det   <= #1 1'b0;
            err_cor   <= #1 1'b0;
            in_d1     <= #1 1'b1;
            in_d2     <= #1 1'b1;
        end else begin
            state     <= #1 stateNxt;
            baud_acc  <= #1 baud_accNxt;
            bit_idx   <= #1 bit_idxNxt;
            d_reg     <= #1 d_regNxt;
            p_reg     <= #1 p_regNxt;
            data_out  <= #1 data_outNxt;
            err_det   <= #1 err_detNxt;
            err_cor   <= #1 err_corNxt;
            in_d1     <= #1 in_d1Nxt;
            in_d2     <= #1 in_d2Nxt;
        end
    end

    // --- Combinational Logic Block ---
    reg P0_err, P1_err, P2_err, P3_err, P4_err, P5_err;
    reg [8:0] D_corrected;
    reg bit_corrected;

    always @* begin
        stateNxt    = state;
        baud_accNxt = baud_acc + BAUD_INC; // Default accumulate
        bit_idxNxt  = bit_idx;
        d_regNxt    = d_reg;
        p_regNxt    = p_reg;
        data_outNxt = data_out;
        err_detNxt  = err_det;
        err_corNxt  = err_cor;
        in_d1Nxt    = in;
        in_d2Nxt    = in_d1;
        
        D_corrected = d_reg;
        bit_corrected = 1'b0;
        P0_err = 0; P1_err = 0; P2_err = 0; P3_err = 0; P4_err = 0; P5_err = 0;

        case (state)
            STATE_IDLE: begin
                baud_accNxt = baud_acc; // Don't accumulate in idle
                err_detNxt = 1'b0;
                err_corNxt = 1'b0;
                if (in_d2 == 1'b1 && in_d1 == 1'b0) begin
                    baud_accNxt = 17'h8000; 
                    stateNxt    = STATE_START;
                end
            end
            
            STATE_START: begin
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    if (in_d2 == 1'b0) begin 
                        bit_idxNxt = 4'd0;
                        stateNxt   = STATE_DATA;
                    end else begin
                        stateNxt   = STATE_IDLE; 
                    end
                end
            end

            STATE_DATA: begin
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    d_regNxt[bit_idx] = in_d2;
                    bit_idxNxt = bit_idx + 1'b1;
                    if (bit_idx == 4'd8) begin
                        bit_idxNxt = 4'd0;
                        stateNxt = STATE_PARITY;
                    end
                end
            end

            STATE_PARITY: begin
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    p_regNxt[bit_idx] = in_d2;
                    bit_idxNxt = bit_idx + 1'b1;
                    if (bit_idx == 4'd5) begin
                        bit_idxNxt = 4'd0;
                        stateNxt = STATE_STOP;
                    end
                end
            end

            STATE_STOP: begin
            {baud_accNxt} = baud_acc + BAUD_INC;
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    stateNxt = STATE_IDLE; 
                    
                    // --- 2D Parity Matrix Validation & Correction ---
                    P0_err = (~(d_reg[0] ^ d_reg[1] ^ d_reg[2]) != p_reg[0]);
                    P1_err = (~(d_reg[3] ^ d_reg[4] ^ d_reg[5]) != p_reg[1]);
                    P2_err = (~(d_reg[6] ^ d_reg[7] ^ d_reg[8]) != p_reg[2]);
                    P3_err = (~(d_reg[0] ^ d_reg[3] ^ d_reg[6]) != p_reg[3]);
                    P4_err = (~(d_reg[1] ^ d_reg[4] ^ d_reg[7]) != p_reg[4]);
                    P5_err = (~(d_reg[2] ^ d_reg[5] ^ d_reg[8]) != p_reg[5]);
                    
                    err_detNxt = (P0_err | P1_err | P2_err | P3_err | P4_err | P5_err);
                    
                    //Handles the corrupted Parity even though the data bit is not corrupted.
                    if (P0_err && P3_err) begin D_corrected[0] = ~d_reg[0]; bit_corrected = 1'b1; end
                    if (P0_err && P4_err) begin D_corrected[1] = ~d_reg[1]; bit_corrected = 1'b1; end
                    if (P0_err && P5_err) begin D_corrected[2] = ~d_reg[2]; bit_corrected = 1'b1; end
                    if (P1_err && P3_err) begin D_corrected[3] = ~d_reg[3]; bit_corrected = 1'b1; end
                    if (P1_err && P4_err) begin D_corrected[4] = ~d_reg[4]; bit_corrected = 1'b1; end
                    if (P1_err && P5_err) begin D_corrected[5] = ~d_reg[5]; bit_corrected = 1'b1; end
                    if (P2_err && P3_err) begin D_corrected[6] = ~d_reg[6]; bit_corrected = 1'b1; end
                    if (P2_err && P4_err) begin D_corrected[7] = ~d_reg[7]; bit_corrected = 1'b1; end
                    if (P2_err && P5_err) begin D_corrected[8] = ~d_reg[8]; bit_corrected = 1'b1; end
                    
                    err_corNxt = bit_corrected;
                    data_outNxt = D_corrected[7:0]; 
                end
            end
        endcase
    end
endmodule