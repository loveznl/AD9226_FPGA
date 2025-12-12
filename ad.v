`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/07/16 21:14:36
// Design Name: 
// Module Name: dual_ad9226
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


module ad(
    input 			rst_n,	// 外部复位
	input 			clk,	// 外部时钟50Mhz
	
	input 			Otr_A,		// 通道A超出范围
	input	[11:0]	Adc_In_A,	// 通道A输入数据
	output			Adc_Clk_A,	// 通道A时钟
	
	input 			Otr_B,		// 通道B超出范围
	input	[11:0]	Adc_In_B,	// 通道B输入数据
	output			Adc_Clk_B,	// 通道B时钟
	
	input cs,
    input sclk,
    input mosi,
    output reg miso
    );

// 根据AD9226的时序，AD9226的数据会延时3.5ns~7ns
// 所以Adc_ReadClk_65M相对于Adc_Clk_65M滞后4ns的时候读的数据才会稳定，不会出现毛刺
wire Adc_ReadClk_65M;			// 65MHz时钟
wire Clk_130M;					// 130MHz时钟
wire Adc_Clk_65M;				// 65MHz的ADC时钟

reg [11:0] Adc_Data_CHA;		
reg [11:0] Adc_Data_CHB;		

assign Adc_Clk_A = Adc_Clk_65M;
assign Adc_Clk_B = Adc_Clk_65M;

  clkout u_clkout
   (
    .clk_out1(Adc_Clk_65M),     
    .clk_out2(Adc_ReadClk_65M),     
    .resetn(rst_n), 
    .locked(),       
    .clk_in1(clk)
    );  

reg [9:0]addr_ram1_in;
always @(posedge Adc_ReadClk_65M or negedge rst_n)
if (!rst_n) begin
    addr_ram1_in <= 0;
    Adc_Data_CHA <= 0;
end
else begin
    addr_ram1_in <= addr_ram1_in + 1;
	Adc_Data_CHA <= Adc_In_A^12'hFFF; /* 输入到AD9226的信号是反相的所以需要取反一下 */
end

reg [9:0]addr_ram2_in;
always @(posedge Adc_ReadClk_65M or negedge rst_n)
if (!rst_n) begin
    addr_ram2_in <= 0;
    Adc_Data_CHB <= 0;
end
else begin
    addr_ram2_in <= addr_ram2_in + 1;
	Adc_Data_CHB <= Adc_In_B^12'hFFF; 
end 

//===定义读写寄存器cmd======================================================== 
parameter  write_ad1_start  = 16'h4005;
parameter  Write_ad1_stop   = 16'h4001;
parameter  read_ad1_enb     = 16'h4002;
parameter  read_ad1_start   = 16'h4003;

parameter  ad_check         = 16'h4006;
parameter  ad_check_finish  = 16'h4007;

parameter  write_ad2_start  = 16'h4008;
parameter  Write_ad2_stop   = 16'h4009;
parameter  read_ad2_enb     = 16'h400a;
parameter  read_ad2_start   = 16'h400b;

parameter  both_stop        = 16'h400c;
parameter  both_start       = 16'h400d;


reg  [15:0]    cmd_reg;         //命令
reg  [3:0]     data_cnt;
reg  [1:0]     state;
reg  [15:0]    mosi_data ;      //接收数据reg

wire  [15:0]    r_ad1_data;
reg  [10:0]    read_ad1_cnt;
wire  [15:0]    r_ad2_data;
reg  [10:0]    read_ad2_cnt;

//sclk边沿检测
reg pose_sclk0,pose_sclk1;
wire pedge_sclk_flag;
always@(posedge clk or negedge rst_n) begin
if(!rst_n) begin
    pose_sclk0 <= 0;
    pose_sclk1 <= 0;
end
else begin
    pose_sclk0 <= sclk;
    pose_sclk1 <= pose_sclk0;
end
end
assign pedge_sclk_flag = ((pose_sclk0) && (!pose_sclk1)) ; 

//cs边沿检测
reg edge_cs0,edge_cs1;
wire nedge_cs_flag,pedge_cs_flag;
always@(posedge clk or negedge rst_n) begin
if(!rst_n) begin
    edge_cs0 <= 0;
    edge_cs1 <= 0;
end
else begin
    edge_cs0 <= cs;
    edge_cs1 <= edge_cs0;
end
end
assign nedge_cs_flag = ((!edge_cs0) && (edge_cs1));
assign pedge_cs_flag = ((edge_cs0) && (!edge_cs1));

//cs启动
reg cs_state;
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        cs_state <= 0;
    else if(nedge_cs_flag)
        cs_state <= 1;
    else if (pedge_cs_flag) 
        cs_state <= 0;
    else
        cs_state <= cs_state;
end

//spi数据接收
reg w_ad1_state;
reg r_ad1_state;
reg ad1_enb_state;

reg w_ad2_state;
reg r_ad2_state;
reg ad2_enb_state;
reg [15:0]check;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state           <= 0;
        cmd_reg         <= 0;
        mosi_data       <= 0;
        data_cnt        <= 0;
        w_ad1_state     <= 1;
        r_ad1_state     <= 0;
        ad1_enb_state   <= 0;
        read_ad1_cnt    <= 0;
        w_ad2_state     <= 1;
        r_ad2_state     <= 0;
        ad2_enb_state   <= 0;
        read_ad2_cnt    <= 0;
        check           <= 0;
    end
    else if((cs_state) && (pedge_sclk_flag))begin
        case (state)
            0: begin
                case(data_cnt)
                    0:begin  cmd_reg[15] <= mosi; miso <= check[15]; data_cnt <= data_cnt + 1; end     
                    1:begin  cmd_reg[14] <= mosi; miso <= check[14]; data_cnt <= data_cnt + 1; end
                    2:begin  cmd_reg[13] <= mosi; miso <= check[13]; data_cnt <= data_cnt + 1; end 
                    3:begin  cmd_reg[12] <= mosi; miso <= check[13]; data_cnt <= data_cnt + 1; end
                    4:begin  cmd_reg[11] <= mosi; miso <= check[12]; data_cnt <= data_cnt + 1; end
                    5:begin  cmd_reg[10] <= mosi; miso <= check[10]; data_cnt <= data_cnt + 1; end
                    6:begin  cmd_reg[9] <= mosi;  miso <= check[9];  data_cnt <= data_cnt + 1; end
                    7:begin  cmd_reg[8] <= mosi;  miso <= check[8];  data_cnt <= data_cnt + 1; end     
                    8:begin  cmd_reg[7] <= mosi;  miso <= check[7];  data_cnt <= data_cnt + 1; end
                    9:begin  cmd_reg[6] <= mosi;  miso <= check[6];  data_cnt <= data_cnt + 1; end
                    10:begin cmd_reg[5] <= mosi;  miso <= check[5];  data_cnt <= data_cnt + 1; end
                    11:begin cmd_reg[4] <= mosi;  miso <= check[4];  data_cnt <= data_cnt + 1; end
                    12:begin cmd_reg[3] <= mosi;  miso <= check[3];  data_cnt <= data_cnt + 1; end
                    13:begin cmd_reg[2] <= mosi;  miso <= check[2];  data_cnt <= data_cnt + 1; end
                    14:begin cmd_reg[1] <= mosi;  miso <= check[1];  data_cnt <= data_cnt + 1; end
                    15:begin cmd_reg[0] <= mosi;  miso <= check[0];  data_cnt <= data_cnt + 1;  state <= 1; end   
                endcase 
            end      
            1: begin
                case (cmd_reg)
                    Write_ad1_stop: begin
                        w_ad1_state <= 0;
                        state <= 0;
                    end 
                    read_ad1_enb: begin
                        ad1_enb_state <= 1;
                        state <= 0;
                    end
                    read_ad1_start: begin
                        case(data_cnt)
                            0:begin   miso <= r_ad1_data[15];  data_cnt <= data_cnt + 1; end     
                            1:begin   miso <= r_ad1_data[14];  data_cnt <= data_cnt + 1; end
                            2:begin   miso <= r_ad1_data[13];  data_cnt <= data_cnt + 1; end 
                            3:begin   miso <= r_ad1_data[12];  data_cnt <= data_cnt + 1; end
                            4:begin   miso <= r_ad1_data[11];  data_cnt <= data_cnt + 1; end
                            5:begin   miso <= r_ad1_data[10];  data_cnt <= data_cnt + 1; end
                            6:begin   miso <= r_ad1_data[9];   data_cnt <= data_cnt + 1; end
                            7:begin   miso <= r_ad1_data[8];   data_cnt <= data_cnt + 1; end     
                            8:begin   miso <= r_ad1_data[7];   data_cnt <= data_cnt + 1; end
                            9:begin   miso <= r_ad1_data[6];   data_cnt <= data_cnt + 1; end
                            10:begin  miso <= r_ad1_data[5];   data_cnt <= data_cnt + 1; end
                            11:begin  miso <= r_ad1_data[4];   data_cnt <= data_cnt + 1; end
                            12:begin  miso <= r_ad1_data[3];   data_cnt <= data_cnt + 1; end
                            13:begin  miso <= r_ad1_data[2];   data_cnt <= data_cnt + 1; end
                            14:begin  miso <= r_ad1_data[1];   data_cnt <= data_cnt + 1; end
                            15:begin  miso <= r_ad1_data[0];   data_cnt <= data_cnt + 1;  
                                    if(read_ad1_cnt == 1023) begin
                                        read_ad1_cnt <= 0;
                                        state <= 0;
                                    end
                                    else begin
                                        read_ad1_cnt <= read_ad1_cnt + 1;
                                    end   

                                end   
                        endcase 
                    end 
                    write_ad1_start: begin
                        w_ad1_state <= 1;
                        state <= 0;
                    end
                    Write_ad2_stop: begin
                        w_ad2_state <= 0;
                        state <= 0;
                    end 
                    read_ad2_enb: begin
                        ad2_enb_state <= 1;
                        state <= 0;
                    end
                    read_ad2_start: begin
                        case(data_cnt)
                            0:begin   miso <= r_ad2_data[15];  data_cnt <= data_cnt + 1; end     
                            1:begin   miso <= r_ad2_data[14];  data_cnt <= data_cnt + 1; end
                            2:begin   miso <= r_ad2_data[13];  data_cnt <= data_cnt + 1; end 
                            3:begin   miso <= r_ad2_data[12];  data_cnt <= data_cnt + 1; end
                            4:begin   miso <= r_ad2_data[11];  data_cnt <= data_cnt + 1; end
                            5:begin   miso <= r_ad2_data[10];  data_cnt <= data_cnt + 1; end
                            6:begin   miso <= r_ad2_data[9];   data_cnt <= data_cnt + 1; end
                            7:begin   miso <= r_ad2_data[8];   data_cnt <= data_cnt + 1; end     
                            8:begin   miso <= r_ad2_data[7];   data_cnt <= data_cnt + 1; end
                            9:begin   miso <= r_ad2_data[6];   data_cnt <= data_cnt + 1; end
                            10:begin  miso <= r_ad2_data[5];   data_cnt <= data_cnt + 1; end
                            11:begin  miso <= r_ad2_data[4];   data_cnt <= data_cnt + 1; end
                            12:begin  miso <= r_ad2_data[3];   data_cnt <= data_cnt + 1; end
                            13:begin  miso <= r_ad2_data[2];   data_cnt <= data_cnt + 1; end
                            14:begin  miso <= r_ad2_data[1];   data_cnt <= data_cnt + 1; end
                            15:begin  miso <= r_ad2_data[0];   data_cnt <= data_cnt + 1;  
                                    if(read_ad2_cnt == 1023) begin
                                        read_ad2_cnt <= 0;
                                        state <= 0;
                                    end
                                    else begin
                                        read_ad2_cnt <= read_ad2_cnt + 1;
                                    end   

                                end   
                        endcase 
                    end 
                    write_ad2_start: begin
                        w_ad2_state <= 1;
                        state <= 0;
                    end
                    ad_check: begin
                        check <= 1500;
                        state <= 0;
                    end  
                    ad_check_finish: begin
                        check <= 0;
                        state <= 0;
                    end 
                    both_start: begin
                        w_ad1_state <= 1;
                        w_ad2_state <= 1;
                        state <= 0;
                    end 
                    both_stop: begin
                        w_ad1_state <= 0;
                        w_ad2_state <= 0;
                        state <= 0;
                    end 
                    default: state <= 0;
                endcase
            end                                                         
        endcase
    end
    else begin
        state <= state;
    end
end

ad1_ram u_ad1_ram (
  .clka(Adc_ReadClk_65M),    // input wire clka
  .wea(w_ad1_state),      // input wire [0 : 0] wea
  .addra({1'b0,addr_ram1_in}),  // input wire [10 : 0] addra
  .dina(Adc_Data_CHA),    // input wire [15 : 0] dina
  .clkb(clk),    // input wire clkb
  .enb(ad1_enb_state),      // input wire enb
  .addrb(read_ad1_cnt),  // input wire [10 : 0] addrb
  .doutb(r_ad1_data)  // output wire [15 : 0] doutb
);

ad2_ram u_ad2_ram (
  .clka(Adc_ReadClk_65M),    // input wire clka
  .wea(w_ad2_state),      // input wire [0 : 0] wea
  .addra({1'b0,addr_ram2_in}),  // input wire [10 : 0] addra
  .dina(Adc_Data_CHB),    // input wire [15 : 0] dina
  .clkb(clk),    // input wire clkb
  .enb(ad2_enb_state),      // input wire enb
  .addrb(read_ad2_cnt),  // input wire [10 : 0] addrb
  .doutb(r_ad2_data)  // output wire [15 : 0] doutb
);


endmodule
