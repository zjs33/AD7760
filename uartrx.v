module uart_byte_rx(
    input Clk,          // 模块全局时钟输入，100M
    input Rst_n,        // 复位信号输入，低有效
    input [2:0] baud_set, // 波特率设置
    input uart_rx,      // 串口输入信号
    
    output reg [7:0] data_byte, // 串口接收的 1byte 数据
    output reg Rx_Done          // 1byte 数据接收完成标志
);

    // --- 信号同步与下降沿检测 ---
    reg uart_rx_sync1, uart_rx_sync2;
    reg uart_rx_reg1, uart_rx_reg2;
    wire uart_rx_nedge;

    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) begin
            uart_rx_sync1 <= 1'b1;
            uart_rx_sync2 <= 1'b1;
            uart_rx_reg1  <= 1'b1;
            uart_rx_reg2  <= 1'b1;
        end else begin
            uart_rx_sync1 <= uart_rx;
            uart_rx_sync2 <= uart_rx_sync1;
            uart_rx_reg1  <= uart_rx_sync2;
            uart_rx_reg2  <= uart_rx_reg1;
        end
    end
	
	
	//下降沿检测
    assign uart_rx_nedge = !uart_rx_reg1 & uart_rx_reg2;

    // --- 波特率分频逻辑 (100MHz / (Baud * 4)) ---
    reg [15:0] bps_DR;
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n)
            bps_DR <= 16'd2603; // 默认 9600
        else begin
            case(baud_set)
                0: bps_DR <= 16'd2603; // 9600:    100M/(9600*4) - 1
                1: bps_DR <= 16'd1301; // 19200
                2: bps_DR <= 16'd650;  // 38400
                3: bps_DR <= 16'd433;  // 57600
                4: bps_DR <= 16'd216;  // 115200
                5: bps_DR <= 16'd26;   // 921600:  100M/(921600*4) - 1 = 26.12
                default: bps_DR <= 16'd2603;
            endcase
        end
    end

    // --- 采样时钟生成 ---
    reg [15:0] div_cnt;
    reg bps_clk;
    reg uart_state;

    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n)
            div_cnt <= 16'd0;
        else if(uart_state) begin
            if(div_cnt == bps_DR)
                div_cnt <= 16'd0;
            else
                div_cnt <= div_cnt + 1'b1;
        end else
            div_cnt <= 16'd0;
    end

    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) bps_clk <= 1'b0;
        else if(div_cnt == 16'd1) bps_clk <= 1'b1;
        else bps_clk <= 1'b0;
    end

    // --- 采样计数与多数决判定 ---
    reg [5:0] bps_cnt;   // 4倍采样，10位数据共 40 个采样点
    reg [1:0] START_BIT;
    reg [1:0] STOP_BIT;
    reg [1:0] data_byte_pre [7:0];

    // 核心状态控制
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n)
            uart_state <= 1'b0;
        else if(uart_rx_nedge)
            uart_state <= 1'b1;
        // 判定完成或起始位错误(在第3个采样点判定)或停止位错误
        else if(Rx_Done || (bps_cnt == 6'd3 && START_BIT > 2'd1)) 
            uart_state <= 1'b0;
        else
            uart_state <= uart_state;
    end

    // 采样点计数
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) 
            bps_cnt <= 6'd0;
        else if(bps_cnt == 6'd39 || !uart_state)
            bps_cnt <= 6'd0;
        else if(bps_clk)
            bps_cnt <= bps_cnt + 1'b1;
    end

    // 接收完成标志
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) Rx_Done <= 1'b0;
        else if(bps_cnt == 6'd39) Rx_Done <= 1'b1;
        else Rx_Done <= 1'b0;
    end

    // 多点采样累加逻辑 (在每个 bit 的第 1, 2 个采样点进行累加)
    integer i;
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) begin
            START_BIT <= 2'd0;
            STOP_BIT <= 2'd0;
            for(i=0; i<8; i=i+1) data_byte_pre[i] <= 2'd0;
        end else if(bps_clk) begin
            case(bps_cnt)
                0: begin
                    START_BIT <= 2'd0;
                    STOP_BIT <= 2'd0;
                    for(i=0; i<8; i=i+1) data_byte_pre[i] <= 2'd0;
                end
                1, 2:   START_BIT <= START_BIT + uart_rx_sync2;
                5, 6:   data_byte_pre[0] <= data_byte_pre[0] + uart_rx_sync2;
                9, 10:  data_byte_pre[1] <= data_byte_pre[1] + uart_rx_sync2;
                13, 14: data_byte_pre[2] <= data_byte_pre[2] + uart_rx_sync2;
                17, 18: data_byte_pre[3] <= data_byte_pre[3] + uart_rx_sync2;
                21, 22: data_byte_pre[4] <= data_byte_pre[4] + uart_rx_sync2;
                25, 26: data_byte_pre[5] <= data_byte_pre[5] + uart_rx_sync2;
                29, 30: data_byte_pre[6] <= data_byte_pre[6] + uart_rx_sync2;
                33, 34: data_byte_pre[7] <= data_byte_pre[7] + uart_rx_sync2;
                37, 38: STOP_BIT <= STOP_BIT + uart_rx_sync2;
                default: ;
            endcase
        end
    end

    // 数据位最终判定 (2个点中只要有1个为高即判为1)
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n)
            data_byte <= 8'd0;
        else if(bps_cnt == 6'd39) begin
            data_byte[0] <= (data_byte_pre[0] >= 2'd1);
            data_byte[1] <= (data_byte_pre[1] >= 2'd1);
            data_byte[2] <= (data_byte_pre[2] >= 2'd1);
            data_byte[3] <= (data_byte_pre[3] >= 2'd1);
            data_byte[4] <= (data_byte_pre[4] >= 2'd1);
            data_byte[5] <= (data_byte_pre[5] >= 2'd1);
            data_byte[6] <= (data_byte_pre[6] >= 2'd1);
            data_byte[7] <= (data_byte_pre[7] >= 2'd1);
        end
    end

endmodule