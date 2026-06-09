`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 06/08/2026 11:54:21 PM
// Design Name: TX Entity
// Module Name: UARTwECtx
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

module UARTwECtx (
    input  wire       clk,
    input  wire       rst,
    input  wire       vld,
    input  wire [7:0] dataFrame,
    output wire       rdy,
    output wire       out
);

    //STATES
    localparam STATE_IDLE   = 3'd0;
    localparam STATE_START  = 3'd1;
    localparam STATE_DATA   = 3'd2;
    localparam STATE_PARITY = 3'd3;
    localparam STATE_STOP   = 3'd4;
    
    localparam BAUD_INC = 17'd6040; // 921.6kHz at 10MHz
    
    //Registers
    reg [2:0]  state,       stateNxt;
    reg [16:0] baud_acc,    baud_accNxt; 
    reg [3:0]  bit_idx,     bit_idxNxt;
    reg        out_reg,     out_regNxt;
    
    // Holding registers so payload doesn't change mid-transmission
    reg [8:0]  d_reg,       d_regNxt;
    reg [5:0]  p_reg,       p_regNxt;

    // --- Internal Combinational Math ---
    wire [8:0] D = {1'b0, dataFrame}; // Pad to 9 bits (3x3 Matrix)
    wire P0 = ~(D[0] ^ D[1] ^ D[2]);
    wire P1 = ~(D[3] ^ D[4] ^ D[5]);
    wire P2 = ~(D[6] ^ D[7] ^ D[8]);
    wire P3 = ~(D[0] ^ D[3] ^ D[6]);
    wire P4 = ~(D[1] ^ D[4] ^ D[7]);
    wire P5 = ~(D[2] ^ D[5] ^ D[8]);

    assign rdy = (state == STATE_IDLE);
    assign out = out_reg;

    //Sequential Block
    always @(posedge clk) begin
        if (rst) begin
            state    <= #1 STATE_IDLE;
            baud_acc <= #1 17'd0;
            bit_idx  <= #1 4'd0;
            out_reg  <= #1 1'b1; 
            d_reg    <= #1 9'd0;
            p_reg    <= #1 6'd0;
        end else begin
            state    <= #1 stateNxt;
            baud_acc <= #1 baud_accNxt;
            bit_idx  <= #1 bit_idxNxt;
            out_reg  <= #1 out_regNxt;
            d_reg    <= #1 d_regNxt;
            p_reg    <= #1 p_regNxt;
        end
    end

    // --- Combinational Block ---
    always @* begin
        // Default Assignments
        stateNxt    = state;
        baud_accNxt = baud_acc + BAUD_INC; // Default accumulate
        bit_idxNxt  = bit_idx;
        out_regNxt  = out_reg;
        d_regNxt    = d_reg;
        p_regNxt    = p_reg;
        
        case (state)
            STATE_IDLE: begin
                out_regNxt  = 1'b1; 
                baud_accNxt = 17'd0; 
                if (vld) begin
                    d_regNxt = D;
                    p_regNxt = {P5, P4, P3, P2, P1, P0};
                    bit_idxNxt = 4'd0;
                    stateNxt = STATE_START;
                end
            end
            
            STATE_START: begin
                out_regNxt = 1'b0; 
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    bit_idxNxt = 4'd0;
                    stateNxt = STATE_DATA;
                end
            end

            STATE_DATA: begin
                out_regNxt = d_reg[bit_idx]; 
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    bit_idxNxt = bit_idx + 1'b1;
                    if (bit_idx == 4'd8) begin
                        bit_idxNxt = 4'd0;
                        stateNxt = STATE_PARITY;
                    end
                end
            end

            STATE_PARITY: begin
                out_regNxt = p_reg[bit_idx]; 
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    bit_idxNxt = bit_idx + 1'b1;
                    if (bit_idx == 4'd5) begin
                        bit_idxNxt = 4'd0;
                        stateNxt = STATE_STOP;
                    end
                end
            end

            STATE_STOP: begin
                out_regNxt = 1'b1; 
                if (baud_acc + BAUD_INC >= 17'h10000) begin
                    baud_accNxt = baud_acc + BAUD_INC - 17'h10000; 
                    stateNxt = STATE_IDLE;
                end
            end
        endcase
    end
endmodule