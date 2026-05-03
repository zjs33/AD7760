// =================================================================================
// Module Name: TOP1_7760touart
// Description: AD7760 Data Acquisition Top Level (With Start/Stop & Sample Num Control)
// =================================================================================

module TOP1_7760touart(
    input           clk_in1,     
    input           resetn,      

    // AD7760 接口
    output          ad_nreset,
    output          ad_ncs,
    output          ad_nrd_wr,
    output          ad_nsync,
    input           ad_ndrdy,
    inout  [15:0]   ad_pard,
    output          ad_mclk,
    
    // UART 接口
    input           uart_rx,
    output          uart_tx,
    
    // 指示灯 (低电平点亮)
    output          led2,
    output          led3
);

    // --- 1. PLL 时钟模块 ---
    wire clk_100m, clk_40m, locked;
    clk_wiz_0 instance_name (
        .clk_in1(clk_in1), .clk_out1(clk_100m), .clk_out2(clk_40m), 
        .resetn(resetn), .locked(locked)
    );
    assign ad_mclk = clk_40m;
    wire sys_rst_n = resetn & locked;

    // --- 2. UART 接收与指令解析 (100MHz 时钟域) ---
    wire [15:0] cmd_data;
    wire        cmd_vld;
    
    // 寄存器与脉冲信号定义
    reg  [1:0]  ad_mode_reg;
    reg         led2_reg;
    reg  [31:0] sample_num_reg; 
    
    reg         start_config_pulse;
    reg         start_acq_pulse;
    reg         stop_acq_pulse;

    uart_data_rx #(.DATA_WIDTH(16), .MSB_FIRST(1)) u_uart_rx (
        .Clk(clk_100m), .Rst_n(sys_rst_n), .uart_rx(uart_rx),
        .Baud_Set(3'd5), .data(cmd_data), .Rx_Done(cmd_vld), .timeout_flag()
    );

    // 统一指令解析
    always @(posedge clk_100m or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            ad_mode_reg        <= 2'b00;
            led2_reg           <= 1'b1;  // LED2 低电平亮，复位默认熄灭(1)
            sample_num_reg     <= 32'd0; // 默认 0 (连续采集)
            start_config_pulse <= 1'b0;
            start_acq_pulse    <= 1'b0;
            stop_acq_pulse     <= 1'b0;
        end else begin
            // 默认清除脉冲，确保只维持一个时钟周期
            start_config_pulse <= 1'b0;
            start_acq_pulse    <= 1'b0;
            stop_acq_pulse     <= 1'b0;

            if(cmd_vld) begin
                case(cmd_data)
                    // --- 动作控制指令 ---
                    16'h5501: start_config_pulse <= 1'b1; // 启动配置
                    16'h5502: start_acq_pulse    <= 1'b1; // 开始采集
                    16'h5503: stop_acq_pulse     <= 1'b1; // 停止采集

                    // --- 采样点数设定指令 ---
                    16'h5510: sample_num_reg     <= 32'd0;    // 无限连续采集
                    16'h5511: sample_num_reg     <= 32'd1024; // 采 1024 点
                    16'h5512: sample_num_reg     <= 32'd10080; // 采 10080 点

                    // --- 模式与状态控制 ---
                    16'h55A0: ad_mode_reg        <= 2'b00; // Normal Mode
					16'h55A1: ad_mode_reg        <= 2'b01; // Modulator Mode
                    16'h55A2: ad_mode_reg        <= 2'b10; // Low Power Mode
					
                    16'h55CC: led2_reg           <= 1'b0;  // 亮起 LED2 (低电平)
                    16'h55DD: led2_reg           <= 1'b1;  // 熄灭 LED2 (高电平)
                    default: ; // 忽略未知指令
                endcase
            end
        end
    end

    // --- 跨时钟域同步 (100MHz -> 40MHz) ---
    wire start_config_40m;
    wire start_acq_40m;
    wire stop_acq_40m;
    
    pulse_cdc cdc_config (.clk_a(clk_100m), .pulse_a(start_config_pulse), .clk_b(clk_40m), .pulse_b(start_config_40m));
    pulse_cdc cdc_acq    (.clk_a(clk_100m), .pulse_a(start_acq_pulse),    .clk_b(clk_40m), .pulse_b(start_acq_40m));
    pulse_cdc cdc_stop   (.clk_a(clk_100m), .pulse_a(stop_acq_pulse),     .clk_b(clk_40m), .pulse_b(stop_acq_40m));

    // --- 3. AD7760 驱动 (40MHz 时钟域) ---
    wire [31:0] ad_data_raw;
    wire        ad_vld_raw;
    wire        ad_acq_done;

    ad7760_driver u_ad_driver (
        .clk           (clk_40m), 
        .rst_n         (sys_rst_n),
        
        // 配置控制
        .start_config  (start_config_40m), 
        .mode_select   (ad_mode_reg),
        .config_done   (), 
        
        // 采集控制
        .start_acq     (start_acq_40m),
        .stop_acq      (stop_acq_40m),
        .sample_num    (sample_num_reg),
        .acq_done      (ad_acq_done),
        
        // 数据接口
        .ad_data_out   (ad_data_raw), 
        .ad_data_vld   (ad_vld_raw),
        
        // 物理管脚
        .ad_nreset     (ad_nreset), 
        .ad_ncs        (ad_ncs), 
        .ad_nrd_wr     (ad_nrd_wr),
        .ad_nsync      (ad_nsync), 
        .ad_ndrdy      (ad_ndrdy), 
        .ad_pard       (ad_pard)
    );

    // --- 4. FIFO ---
    wire [15:0] fifo_dout;
    wire fifo_empty, wr_rst_busy, rd_rst_busy;
    reg fifo_rd_en;
    
    dcfifo your_instance_name (
        .rst          (!sys_rst_n), 
        .wr_clk       (clk_40m), 
        .rd_clk       (clk_100m),
        .din          (ad_data_raw), 
        .wr_en        (ad_vld_raw & !wr_rst_busy),
        .rd_en        (fifo_rd_en), 
        .dout         (fifo_dout), 
        .empty        (fifo_empty),
        .wr_rst_busy  (wr_rst_busy), 
        .rd_rst_busy  (rd_rst_busy)
    );

    // --- 5. UART 发送控制 (100MHz 时钟域) ---
    wire uart_busy;
    reg fifo_rd_en_pre;
    
    always @(posedge clk_100m or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            fifo_rd_en <= 1'b0;
            fifo_rd_en_pre <= 1'b0;
        end else begin
            if(!fifo_empty && !uart_busy && !rd_rst_busy && !fifo_rd_en_pre) begin
                fifo_rd_en <= 1'b1;
                fifo_rd_en_pre <= 1'b1;
            end else begin
                fifo_rd_en <= 1'b0;
                if(!uart_busy) fifo_rd_en_pre <= 1'b0;
            end
        end
    end

    uart_data_tx #(.DATA_WIDTH(16), .MSB_FIRST(1)) u_uart_tx (
        .Clk          (clk_100m), 
        .Rst_n        (sys_rst_n), 
        .data         (fifo_dout), 
        .send_en      (fifo_rd_en),
        .Baud_Set     (3'd5), 
        .uart_tx      (uart_tx), 
        .uart_state   (uart_busy)
    );

    // --- 6. LED 指示逻辑 ---
    reg [23:0] led_flash_cnt;
    reg        led3_reg;
    
    always @(posedge clk_40m or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            led_flash_cnt <= 24'd0;
            led3_reg      <= 1'b1; // LED3 低电平亮，复位默认熄灭(1)
        end else if (ad_vld_raw) begin
            led_flash_cnt <= led_flash_cnt + 1'b1;
            led3_reg      <= led_flash_cnt[23]; 
        end
    end

    assign led2 = led2_reg;
    assign led3 = led3_reg;

endmodule

// =================================================================================
// Submodule: pulse_cdc (简单的脉冲同步器模块)
// =================================================================================
module pulse_cdc(
    input  clk_a, 
    input  pulse_a, 
    input  clk_b, 
    output pulse_b
);
    reg q_a = 0;
    always @(posedge clk_a) if (pulse_a) q_a <= ~q_a;
    
    reg [2:0] q_b;
    always @(posedge clk_b) q_b <= {q_b[1:0], q_a};
    
    assign pulse_b = q_b[2] ^ q_b[1];
endmodule