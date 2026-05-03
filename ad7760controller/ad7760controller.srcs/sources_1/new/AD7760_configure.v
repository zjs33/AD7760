// =================================================================================
// Module Name: ad7760_driver (Optimized Version with Acq Control)
// Clock: 40MHz (1 Cycle = 25ns = 1 MCLK)
// =================================================================================

module ad7760_driver (
    input               clk         , // 40MHz
    input               rst_n       , 
    
    // 配置控制
    input               start_config, // 启动配置
    input       [1:0]   mode_select , // 00:Normal, 01:Mod, 10:LowPower, 11:PWDN
    output reg          config_done , 
    
    // 采集控制 (新增)
    input               start_acq   , // 开始采集使能脉冲或电平
    input               stop_acq    , // 外部中断/强制停止采集脉冲
    input      [31:0]   sample_num  , // 设定采样点数 (设为0表示无限连续采样)
    output reg          acq_done    , // 达到指定采样点数后输出的高电平标志
    
    // 数据接口
    output reg [31:0]   ad_data_out , 
    output reg          ad_data_vld , 
    
    // AD7760 Pin Interface
    output reg          ad_nreset   ,
    output reg          ad_ncs      ,
    output reg          ad_nrd_wr   ,
    output reg          ad_nsync    ,
    input               ad_ndrdy    ,
    inout       [15:0]  ad_pard       
);

    // 状态定义 (增加 S_READY 状态)
    localparam S_IDLE        = 4'd0,
               S_HW_RESET    = 4'd1, 
               S_WAIT_RESET  = 4'd2, 
               S_WR_CR2_ADDR = 4'd3, 
               S_WR_CR2_DATA = 4'd4,
               S_WR_CR1_ADDR = 4'd5, 
               S_WR_CR1_DATA = 4'd6,
               S_WAIT_CS     = 4'd7,
               S_PULSE_SYNC  = 4'd8, 
               S_READY       = 4'd9,  // 新增：配置完成后等待采集指令
               S_ACQ_WAIT    = 4'd10,
               S_ACQ_MSB     = 4'd11,
               S_ACQ_LSB     = 4'd12;

    reg [3:0]   state;
    reg [19:0]  cnt;            
    reg         out_en;         
    reg [15:0]  pard_out_reg;   
    reg [15:0]  cr1_val;
    reg [15:0]  cr2_val;
    
    reg [31:0]  sample_cnt; // 新增：已采样点数计数器
    
    // CDC 同步 ad_ndrdy
    reg [2:0] ndrdy_sync;
    always @(posedge clk) ndrdy_sync <= {ndrdy_sync[1:0], ad_ndrdy};
    wire ndrdy_falling = ndrdy_sync[2] && !ndrdy_sync[1];

    assign ad_pard = out_en ? pard_out_reg : 16'hzzzz;

    // 模式映射
    always @(*) begin
        case (mode_select)
            2'b00: begin cr1_val = 16'h001A; cr2_val = 16'h0002; end // Normal
            2'b01: begin cr1_val = 16'h001A; cr2_val = 16'h0022; end // Modulator
            2'b10: begin cr1_val = 16'h001B; cr2_val = 16'h0006; end // Low Power
            2'b11: begin cr1_val = 16'h001A; cr2_val = 16'h000A; end // Power Down
            default: begin cr1_val = 16'h001A; cr2_val = 16'h0002; end
        endcase
    end

    // 状态机
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE; 
            ad_nreset <= 1'b1; ad_ncs <= 1'b1;
            ad_nrd_wr <= 1'b1; ad_nsync <= 1'b1; out_en <= 1'b0;
            config_done <= 1'b0; ad_data_vld <= 1'b0; cnt <= 0;
            acq_done <= 1'b0; sample_cnt <= 32'd0;
        end else begin
            ad_data_vld <= 1'b0;
            
            // 任何时刻如果有强制停止信号，如果正处于采集状态，可强制退回 S_READY
            // (也可以放在具体状态中判断，下面在 S_ACQ_WAIT 和 S_ACQ_LSB 中做了判断以保证时序完整)
            
            case (state)
                S_IDLE: if (start_config) state <= S_HW_RESET;

                S_HW_RESET: begin
                    ad_nreset <= 1'b0;
                    if (cnt < 20'd10) begin cnt <= cnt + 1; end
                    else begin ad_nreset <= 1'b1; cnt <= 0; state <= S_WAIT_RESET; end
                end

                S_WAIT_RESET: begin
                    if (cnt < 20'd10) cnt <= cnt + 1;
                    else begin cnt <= 0; state <= S_WR_CR2_ADDR; end
                end

                S_WR_CR2_ADDR: begin
                    out_en <= 1'b1; ad_nrd_wr <= 1'b1; pard_out_reg <= 16'h0002;
                    if (cnt < 10) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin ad_ncs <= 1'b1; cnt <= 0; state <= S_WR_CR2_DATA; end
                end
                
                S_WR_CR2_DATA: begin
                    pard_out_reg <= cr2_val;
                    if (cnt < 6) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin ad_ncs <= 1'b1; cnt <= 0; state <= S_WR_CR1_ADDR; end
                end

                S_WR_CR1_ADDR: begin
                    pard_out_reg <= 16'h0001;
                    if (cnt < 10) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin ad_ncs <= 1'b1; cnt <= 0; state <= S_WR_CR1_DATA; end
                end
                
                S_WR_CR1_DATA: begin
                    pard_out_reg <= cr1_val;
                    if (cnt < 6) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin ad_ncs <= 1'b1; cnt <= 0; out_en <= 1'b0; state <= S_WAIT_CS; end
                end

                S_WAIT_CS: begin
                    if (cnt < 20'd10) cnt <= cnt + 1;
                    else begin cnt <= 0; state <= S_PULSE_SYNC; end
                end

                S_PULSE_SYNC: begin
                    ad_nsync <= 1'b0;
                    if (cnt < 20'd8) cnt <= cnt + 1;
                    else begin 
                        ad_nsync <= 1'b1; cnt <= 0; 
                        config_done <= 1'b1; 
                        state <= S_READY; // 修改：配置完成后进入 S_READY，而不是直接采集
                    end
                end

                // 新增：配置完成后的空闲/待命状态
                S_READY: begin
                    ad_nrd_wr <= 1'b1;    // 默认保持高电平
                    if (start_acq) begin  // 接收到开始采集指令
                        sample_cnt <= 32'd0;
                        acq_done   <= 1'b0;
                        state      <= S_ACQ_WAIT;
                    end
                end

                S_ACQ_WAIT: begin
                    ad_nrd_wr <= 1'b0;
                    if (stop_acq) begin 
                        // 外部强制停止
                        state <= S_READY; 
                    end else if (ndrdy_falling) begin
                        state <= S_ACQ_MSB;
                    end
                end

                S_ACQ_MSB: begin
                    if (cnt < 4) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin 
                        ad_data_out[31:16] <= ad_pard; 
                        ad_ncs <= 1'b1; cnt <= 0; 
                        state <= S_ACQ_LSB; 
                    end
                end

                S_ACQ_LSB: begin
                    if (cnt < 4) begin ad_ncs <= 1'b0; cnt <= cnt + 1; end
                    else begin
                        ad_data_out[15:0] <= ad_pard; 
                        ad_ncs <= 1'b1;
                        ad_data_vld <= 1'b1; // 拉高一个时钟周期的数据有效信号
                        cnt <= 0;
                        
                        // 采集计数加1
                        sample_cnt <= sample_cnt + 1'b1;

                        // 判断下一步去哪儿
                        if (stop_acq) begin
                            // 外部中断
                            state <= S_READY;
                        end else if ((sample_num > 0) && (sample_cnt + 1'b1 >= sample_num)) begin
                            // 达到设定的采样点数
                            acq_done <= 1'b1;
                            state <= S_READY;
                        end else begin
                            // 继续下一次采样
                            state <= S_ACQ_WAIT;
                        end
                    end
                end
                
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule