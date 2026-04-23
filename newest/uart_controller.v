`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 04/22/2026 01:14:24 PM
// Design Name: 
// Module Name: uart_controller
// Project Name: 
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



module uart_controller #(
    parameter CLK_FREQ  = 100_000_000,
    parameter BAUD_RATE = 115_200
)(
    input             clk,
    input             reset,

    input             rx,
    output reg        tx,

    input      [7:0]  temp_data,
    input      [7:0]  throttle,
    input             reed_voted,
    input             fail_flag,
    input             faults_any,

    output reg [17:0] faults
);


localparam integer CLKS_PER_BIT = CLK_FREQ / BAUD_RATE;  


localparam integer TX_PERIOD = CLK_FREQ / 10;  

localparam [2:0]
    TX_IDLE  = 3'd0,
    TX_LOAD  = 3'd1,
    TX_START = 3'd2,
    TX_DATA  = 3'd3,
    TX_STOP  = 3'd4;

reg [2:0]  tx_state;
reg [23:0] tx_timer;       
reg [9:0]  tx_baud_cnt;
reg [2:0]  tx_bit_idx;
reg [2:0]  tx_byte_idx;    
reg [7:0]  tx_shift;


reg [7:0]  tx_pkt [0:5];   // [AA][temp][throttle][status][checksum][55]

always @(posedge clk or posedge reset) begin
    if (reset) begin
        tx           <= 1'b1;
        tx_state     <= TX_IDLE;
        tx_timer     <= 0;
        tx_baud_cnt  <= 0;
        tx_bit_idx   <= 0;
        tx_byte_idx  <= 0;
    end else begin
        case (tx_state)

           
            TX_IDLE: begin
                tx <= 1'b1;
                if (tx_timer >= TX_PERIOD - 1) begin
                    tx_timer    <= 0;
                    tx_byte_idx <= 0;
                    tx_state    <= TX_LOAD;
                end else begin
                    tx_timer <= tx_timer + 1;
                end
            end

            
            TX_LOAD: begin
                tx_pkt[0] <= 8'hAA;
                tx_pkt[1] <= temp_data;
                tx_pkt[2] <= throttle;
                tx_pkt[3] <= {5'b0, reed_voted, fail_flag, faults_any};
                tx_pkt[4] <= temp_data ^ throttle ^ {5'b0, reed_voted, fail_flag, faults_any};
                tx_pkt[5] <= 8'h55;
                tx_state  <= TX_START;
            end

            
            TX_START: begin
                tx          <= 1'b0;
                tx_shift    <= tx_pkt[tx_byte_idx];
                tx_baud_cnt <= 0;
                tx_bit_idx  <= 0;
                if (tx_baud_cnt >= CLKS_PER_BIT - 1) begin
                    tx_baud_cnt <= 0;
                    tx_state    <= TX_DATA;
                end else begin
                    tx_baud_cnt <= tx_baud_cnt + 1;
                end
            end

            
            TX_DATA: begin
                tx <= tx_shift[0];
                if (tx_baud_cnt >= CLKS_PER_BIT - 1) begin
                    tx_baud_cnt <= 0;
                    tx_shift    <= {1'b0, tx_shift[7:1]};
                    if (tx_bit_idx == 3'd7) begin
                        tx_state <= TX_STOP;
                    end else begin
                        tx_bit_idx <= tx_bit_idx + 1;
                    end
                end else begin
                    tx_baud_cnt <= tx_baud_cnt + 1;
                end
            end

            
            TX_STOP: begin
                tx <= 1'b1;
                if (tx_baud_cnt >= CLKS_PER_BIT - 1) begin
                    tx_baud_cnt <= 0;
                    if (tx_byte_idx == 3'd5) begin
                        tx_state <= TX_IDLE;     // packet done
                    end else begin
                        tx_byte_idx <= tx_byte_idx + 1;
                        tx_state    <= TX_START; // next byte
                    end
                end else begin
                    tx_baud_cnt <= tx_baud_cnt + 1;
                end
            end

            default: tx_state <= TX_IDLE;
        endcase
    end
end



localparam [2:0]
    RX_IDLE    = 3'd0,
    RX_START   = 3'd1,
    RX_DATA    = 3'd2,
    RX_STOP    = 3'd3,
    RX_PROCESS = 3'd4;


reg rx_ff1, rx_sync;
always @(posedge clk or posedge reset) begin
    if (reset) begin
        rx_ff1  <= 1'b1;
        rx_sync <= 1'b1;
    end else begin
        rx_ff1  <= rx;
        rx_sync <= rx_ff1;
    end
end

reg [2:0]  rx_state;
reg [9:0]  rx_baud_cnt;
reg [2:0]  rx_bit_idx;
reg [1:0]  rx_byte_idx;  
reg [7:0]  rx_shift;
reg [7:0]  rx_buf [0:3]; 

always @(posedge clk or posedge reset) begin
    if (reset) begin
        rx_state     <= RX_IDLE;
        rx_baud_cnt  <= 0;
        rx_bit_idx   <= 0;
        rx_byte_idx  <= 0;
        faults       <= 18'b0;
    end else begin
        case (rx_state)

            
            RX_IDLE: begin
                if (rx_sync == 1'b0) begin
                    rx_baud_cnt <= 0;
                    rx_state    <= RX_START;
                end
            end

           
            RX_START: begin
                if (rx_baud_cnt >= (CLKS_PER_BIT / 2) - 1) begin
                    if (rx_sync == 1'b0) begin
                        rx_baud_cnt <= 0;
                        rx_bit_idx  <= 0;
                        rx_state    <= RX_DATA;
                    end else begin
                        rx_state <= RX_IDLE;  
                    end
                end else begin
                    rx_baud_cnt <= rx_baud_cnt + 1;
                end
            end

           
            RX_DATA: begin
                if (rx_baud_cnt >= CLKS_PER_BIT - 1) begin
                    rx_baud_cnt <= 0;
                    rx_shift    <= {rx_sync, rx_shift[7:1]};  
                    if (rx_bit_idx == 3'd7) begin
                        rx_state <= RX_STOP;
                    end else begin
                        rx_bit_idx <= rx_bit_idx + 1;
                    end
                end else begin
                    rx_baud_cnt <= rx_baud_cnt + 1;
                end
            end

            
            RX_STOP: begin
                if (rx_baud_cnt >= CLKS_PER_BIT - 1) begin
                    rx_baud_cnt             <= 0;
                    rx_buf[rx_byte_idx]     <= rx_shift;
                    rx_state                <= RX_PROCESS;
                end else begin
                    rx_baud_cnt <= rx_baud_cnt + 1;
                end
            end

           
            RX_PROCESS: begin
                if (rx_byte_idx == 2'd3) begin
                    
                    if (rx_buf[0] == 8'hFF) begin
                        faults <= { rx_buf[3][1:0],  
                                    rx_buf[2],        
                                    rx_buf[1] };       
                    end
                    rx_byte_idx <= 0;
                end else begin
                    rx_byte_idx <= rx_byte_idx + 1;
                end
                rx_state <= RX_IDLE;
            end

            default: rx_state <= RX_IDLE;
        endcase
    end
end

endmodule
