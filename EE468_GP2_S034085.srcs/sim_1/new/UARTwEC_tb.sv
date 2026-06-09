`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 06/08/2026 11:59:55 PM
// Design Name: Testbench for TX-RX Module Compatibility with Error Detection
// Module Name: UARTwEC_tb
// Project Name: EE468_GP2_S034085
// Target Devices: 
// Tool Versions: 
// Description: Updated to 8-packet pattern testing data and parity corruptions.
// 
// Dependencies: 
// 
// Revision:
// Revision 0.02 - Added data vs parity bit corruption injection profiling
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

`include "uvm_macros.svh"
import uvm_pkg::*;

// =========================================================
// GLOBAL TYPES (Moved outside interface to fix Vivado parsing bug)
// =========================================================
typedef enum int {
    CLEAN_PKT      = 0,
    DATA_CORRUPT   = 1,
    PARITY_CORRUPT = 2
} packet_type_t;


// --- 1. The Interface & Tasks ---
interface uart_if(input logic clk, input logic rst);

    // Tx Driver Signals
    logic       vldTx;
    logic [7:0] dataIn;
    logic       rdyTx;

    // Rx Driver Signals
    logic [7:0] dataOut;
    logic       ED;
    logic       EC;

    // Physical Lines & Noise
    logic       tx_serialLine;
    logic       rx_serialLine;
    logic       inject_rx_error;

    // Golden Reference Queues
    logic [7:0] expected_queue[$];
    packet_type_t expected_type_queue[$];

    int packets_sent = 0;
    int packets_received = 0;

    //=========================================================
    // Send Packet Task
    // inject_mode:
    //   0 = Clean
    //   1 = Corrupt Data Bit
    //   2 = Corrupt Parity Bit
    //=========================================================
    task send_packet(input logic [7:0] payload,
                     input int inject_mode = 0);

        wait(rdyTx == 1);
        @(posedge clk);

        dataIn = payload;
        vldTx  = 1;
        inject_rx_error = 0;

        expected_queue.push_back(payload);
        expected_type_queue.push_back(packet_type_t'(inject_mode));

        packets_sent++;

        @(posedge clk);

        vldTx = 0;

        wait(rdyTx == 0);

        if (inject_mode == 1) begin
            // Data bit corruption
            repeat(60) @(posedge clk);
            inject_rx_error = 1;
            repeat(11) @(posedge clk);
            inject_rx_error = 0;
        end
        else if (inject_mode == 2) begin
            // Parity bit corruption
            repeat(140) @(posedge clk);
            inject_rx_error = 1;
            repeat(11) @(posedge clk);
            inject_rx_error = 0;
        end

        wait(rdyTx == 1);
        inject_rx_error = 0;

        repeat(50) @(posedge clk);

    endtask

endinterface

// --- 2. The Writer (Driver) Class ---
class uart_writer;
    virtual uart_if vif;

    function new(virtual uart_if v);
        vif = v;
    endfunction

    task run_write_test();
        vif.vldTx = 0;
        vif.dataIn = 0;
        vif.inject_rx_error = 0;
        
        wait(!vif.rst);
        repeat(20) @(posedge vif.clk);

        `uvm_info("WRITER", "Starting 8-Packet Data vs Parity Bit Corruption Profiling", UVM_LOW)
        
        // Send 8 Packets Total
        vif.send_packet(8'hAA, 0); // Pkt 1: Clean
        vif.send_packet(8'h33, 0); // Pkt 2: Clean
        vif.send_packet(8'hFF, 1); // Pkt 3: Data bit Corrupt
        vif.send_packet(8'h89, 0); // Pkt 4: Clean
        vif.send_packet(8'h55, 1); // Pkt 5: Data bit Corrupt
        vif.send_packet(8'hCC, 1); // Pkt 6: Data bit Corrupt
        vif.send_packet(8'h45, 0); // Pkt 7: Clean
        vif.send_packet(8'h12, 2); // Pkt 8: Parity bit Corrupt
        
        `uvm_info("WRITER", "All 8 Packets Transmitted.", UVM_LOW)
    endtask
endclass


// --- 3. The Reader (Scoreboard Monitor) Class ---
// --- 3. The Reader (Scoreboard Monitor) Class ---
class uart_reader;
    virtual uart_if vif;

    function new(virtual uart_if v);
        vif = v;
    endfunction

    task run_read_test();

        logic [7:0] expected_data;
        logic [7:0] raw_uncorrected_data; // To hold the spied corrupted data
        packet_type_t pkt_type;
        string pkt_desc;
        
        logic latched_ED;
        logic latched_EC;

        forever begin

            wait(vif.packets_sent > vif.packets_received);
            
            // Reset latches for the current packet
            latched_ED = 1'b0;
            latched_EC = 1'b0;

            // Use parallel threads to catch the 1-cycle pulse
            fork : monitor_block
                begin // Thread 1: The standard 200-cycle timeout
                    wait(vif.rdyTx == 1);
                    repeat(200) @(posedge vif.clk);
                end
                begin // Thread 2: Actively monitor Error Detect
                    forever begin
                        @(posedge vif.clk);
                        if (vif.ED) latched_ED = 1'b1;
                    end
                end
                begin // Thread 3: Actively monitor Error Correct
                    forever begin
                        @(posedge vif.clk);
                        if (vif.EC) latched_EC = 1'b1;
                    end
                end
            join_any
            
            // Kill the monitoring threads once the wait finishes
            disable monitor_block; 

            expected_data = vif.expected_queue.pop_front();
            pkt_type      = vif.expected_type_queue.pop_front();

            vif.packets_received++;
            
            // SPY ON THE RTL: Grab the raw bits before correction happened!
            raw_uncorrected_data = UARTwEC_tb.U_RX.d_reg[7:0]; 
            
            case(pkt_type)
                CLEAN_PKT:      pkt_desc = "CLEAN TRANSMISSION";
                DATA_CORRUPT:   pkt_desc = "DATA BIT CORRUPTION INJECTED";
                PARITY_CORRUPT: pkt_desc = "PARITY BIT CORRUPTION INJECTED";
                default:        pkt_desc = "UNKNOWN";
            endcase

            //--------------------------------------------------
            // Human Readable Packet Report (Now in Binary!)
            //--------------------------------------------------
            `uvm_info("PACKET_REPORT", $sformatf(
"\n\
====================================================\n\
Packet Number      : %0d\n\
Injection Type     : %s\n\
Expected Data      : %08b\n\
Raw Received Data  : %08b  <-- What the line actually saw\n\
Final Decoded Data : %08b  <-- After Parity Correction\n\
Error Detected     : %0b\n\
Error Corrected    : %0b\n\
====================================================",
                    vif.packets_received, pkt_desc, expected_data, raw_uncorrected_data, vif.dataOut, latched_ED, latched_EC
                ), UVM_LOW)

            //--------------------------------------------------
            // Data Verification
            //--------------------------------------------------
            if (vif.dataOut !== expected_data) begin
                `uvm_error("DATA_MISMATCH", $sformatf("Packet %0d FAILED! Expected=%08b Received=%08b", vif.packets_received, expected_data, vif.dataOut))
            end else begin
                `uvm_info("DATA_MATCH", $sformatf("Packet %0d PASSED. Data Correctly Decoded (%08b)", vif.packets_received, vif.dataOut), UVM_LOW)
            end

            //--------------------------------------------------
            // Injection Analysis
            //--------------------------------------------------
            case(pkt_type)
                CLEAN_PKT: begin
                    if(latched_ED || latched_EC) begin
                        `uvm_warning("UNEXPECTED_FLAGS", $sformatf("Packet %0d was CLEAN but ED=%0b EC=%0b", vif.packets_received, latched_ED, latched_EC))
                    end else begin 
                        `uvm_info("CLEAN_PASS", "Clean transmission behaved as expected.", UVM_LOW)
                    end
                end

                DATA_CORRUPT: begin
                    if(latched_ED) begin
                        `uvm_info("DATA_ERROR_DETECTED", "Receiver detected injected DATA corruption.", UVM_LOW)
                    end else begin
                        `uvm_warning("DATA_ERROR_NOT_DETECTED", "DATA corruption was injected but ED was not asserted.")
                    end

                    if(latched_EC) begin
                        `uvm_info("DATA_ERROR_CORRECTED", "Receiver corrected injected DATA corruption.", UVM_LOW)
                    end else begin
                        `uvm_warning("DATA_ERROR_NOT_CORRECTED", "DATA corruption was injected but EC was not asserted.")
                    end
                end

                PARITY_CORRUPT: begin
                    if(latched_ED) begin
                        `uvm_info("PARITY_ERROR_DETECTED", "Receiver detected injected PARITY corruption.", UVM_LOW)
                    end else begin
                        `uvm_warning("PARITY_ERROR_NOT_DETECTED", "PARITY corruption was injected but ED was not asserted.")
                    end

                    if(latched_EC) begin
                        `uvm_info("PARITY_ERROR_CORRECTED", "Receiver corrected injected PARITY corruption.", UVM_LOW)
                    end
                end
            endcase
        end
    endtask
endclass

// --- 4. The UVM Test Class ---
class uart_test extends uvm_test;
    `uvm_component_utils(uart_test)

    virtual uart_if vif;
    uart_writer writer;
    uart_reader reader;

    function new(string name = "uart_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(virtual uart_if)::get(this, "", "vif", vif))
            `uvm_fatal("NOVIF", "Virtual interface not found!")
        
        writer = new(vif);
        reader = new(vif);
    endfunction

    task run_phase(uvm_phase phase);
        phase.raise_objection(this);
        fork
            writer.run_write_test();
            reader.run_read_test();
        join_any
        
        wait(vif.packets_received == vif.packets_sent);
        repeat(100) @(posedge vif.clk); 
        
        `uvm_info("FINAL", $sformatf("Simulation Complete! Packets Sent: %0d | Correctly Decoded: %0d", vif.packets_sent, vif.packets_received), UVM_LOW)
        phase.drop_objection(this);
    endtask
endclass


// --- 5. The Top Module (Professor's Strict Instantiation) ---
module UARTwEC_tb;

    logic clkTx, clkRx;
    logic rstTx, rstRx;
    
    uart_if vif(.clk(clkTx), .rst(rstTx));
    assign vif.rx_serialLine = vif.tx_serialLine ^ vif.inject_rx_error; 

    // Instantiate Transmitter
    UARTwECtx U_TX (
        .clk(clkTx), 
        .rst(rstTx), 
        .vld(vif.vldTx), 
        .rdy(vif.rdyTx), 
        .dataFrame(vif.dataIn), 
        .out(vif.tx_serialLine)
    );

    // Instantiate Receiver
    UARTwECrx U_RX (
        .clk(clkRx), 
        .rst(rstRx), 
        .vld(1'b0),          
        .rdy(1'b1),          
        .dataFrame(vif.dataOut), 
        .in(vif.rx_serialLine), 
        .errorDetected(vif.ED), 
        .errorCorrected(vif.EC)
   
    );

    // Clock Generation (10 MHz)
    initial begin
        clkTx = 0;
        clkRx = 0;
        forever begin
            #50 clkTx = ~clkTx;
            clkRx = clkTx; 
        end
    end

    // Reset Generation
    initial begin
        rstTx = 1;
        rstRx = 1;
        repeat(5) @(posedge clkTx);
        rstTx = 0;
        rstRx = 0;
    end

    // UVM Boot Sequence
    initial begin
        $dumpfile("uart_uvm_final.vcd");
        $dumpvars(0, UARTwEC_tb); 
        
        uvm_config_db#(virtual uart_if)::set(null, "*", "vif", vif);
        run_test("uart_test");
    end

endmodule