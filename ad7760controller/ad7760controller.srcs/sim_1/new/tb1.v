`timescale 1ns / 1ps
    module tb1();

    // 接口信号
    reg         clk_50m;
    reg         rst_n;
    reg         uart_rx;
    wire        uart_tx;
    
    // AD7760 模拟引脚
    wire        ad_nreset;
    wire        ad_ncs;
    wire        ad_nrd_wr;
    wire        ad_nsync;
    reg         ad_ndrdy;
    wire [15:0] ad_pard;
    wire        ad_mclk;

    // 模拟数据输出 (当 nCS 和 nRD_WR 为低时，AD 吐出数据)
    assign ad_pard = (!ad_ncs && !ad_nrd_wr) ? 16'hABCD : 16'hzzzz;

    // --- 1. 实例化顶层模块 ---
    TOP1_7760touart uut (
        .clk_in1    (clk_50m),
        .resetn     (rst_n),
        .ad_nreset  (ad_nreset),
        .ad_ncs     (ad_ncs),
        .ad_nrd_wr  (ad_nrd_wr),
        .ad_nsync   (ad_nsync),
        .ad_ndrdy   (ad_ndrdy),
        .ad_pard    (ad_pard),
        .ad_mclk    (ad_mclk),
        .uart_rx    (uart_rx),
        .uart_tx    (uart_tx),
        .led2       (),
        .led3       ()
    );

    // --- 2. 时钟产生 ---
    initial clk_50m = 0;
    always #10 clk_50m = ~clk_50m; // 50MHz 外部输入

    // --- 3. 串口发送字节任务 (模拟上位机) ---
    // 921600 波特率，每一位约 1085ns
    task uart_send_byte(input [7:0] byte_data);
        integer i;
        begin
            uart_rx = 0; // 起始位
            #1085;
            for (i = 0; i < 8; i = i + 1) begin
                uart_rx = byte_data[i]; // 数据位 (LSB first)
                #1085;
            end
            uart_rx = 1; // 停止位
            #1085;
        end
    endtask

    // --- 4. 仿真主体流程 ---
    initial begin
        // 初始化信号
        rst_n = 0;
        uart_rx = 1;
        ad_ndrdy = 1;
        
        // 释放复位
        #200;
        rst_n = 1;
        
        // 等待 PLL 锁定 (在仿真中通常需要几十微秒)
        #10000;
        
        // 模拟发送指令 0x5501 (启动采集)
        // 注意：uart_data_rx 设置的是 MSB_FIRST=1
        // 所以我们先发 0x55，再发 0x01
        $display("Sending Command: 0x5501...");
        uart_send_byte(8'h55); 
        uart_send_byte(8'h01);
        
        // 指令发送完毕后，等待一段时间看 pulse_cdc 的反应
        #5000;
        
        // 模拟 AD7760 产生中断信号 (nDRDY 变低)
        // 触发驱动进入 ACQ 状态
        repeat(5) begin
            #2000; 
            ad_ndrdy = 0; // 产生转换完成中断
            #200;
            ad_ndrdy = 1;
        end
        
        #100000;
        $stop;
    end

endmodule