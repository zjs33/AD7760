module uart_data_rx(
    input Clk,              // 100MHz 
    input Rst_n,
    input uart_rx,
    input [2:0] Baud_Set,   // 5 对应 921600
    output reg [DATA_WIDTH - 1 : 0] data,
    output reg Rx_Done,
    output reg timeout_flag
);

    parameter DATA_WIDTH = 32; // 
    parameter MSB_FIRST  = 1;  // 
    
    // --- 内部信号 ---
    wire [7:0] byte_data;
    wire byte_rx_done;
    wire [19:0] TIMEOUT;
    reg [DATA_WIDTH - 1 : 0] data_r;
    reg [8:0] cnt;
    reg [1:0] state;
    reg [31:0] timeout_cnt;
    reg to_cnt_en;

    // --- 1. 例化底层单字节接收模�? ---
    // 确保你的 uart_byte_rx 已经�? 100MHz/4倍采样版�?
    uart_byte_rx uart_byte_rx_inst(
        .Clk(Clk),
        .Rst_n(Rst_n),
        .baud_set(Baud_Set),
        .uart_rx(uart_rx),
        .data_byte(byte_data),
        .Rx_Done(byte_rx_done)
    );

    // --- 2. 超时常数设置 (100MHz 适配) ---
    // 公式: (100M / Baud) * 1.5 倍字节时�?
    assign TIMEOUT = (Baud_Set == 3'd0) ? 20'd156250 : // 9600
                     (Baud_Set == 3'd1) ? 20'd78125  : // 19200
                     (Baud_Set == 3'd2) ? 20'd39062  : // 38400
                     (Baud_Set == 3'd3) ? 20'd26041  : // 57600
                     (Baud_Set == 3'd4) ? 20'd13020  : // 115200
                     (Baud_Set == 3'd5) ? 20'd1620   : // 921600
                                          20'd156250;

    // --- 3. 超时计数逻辑 ---
    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n)
            to_cnt_en <= 1'b0;
        else if(!uart_rx)        // �?测到起始位（低电平）�?始计�?
            to_cnt_en <= 1'b1;
        else if(Rx_Done)         // �?包数据收完关闭计�?
            to_cnt_en <= 1'b0;
    end

    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) begin
            timeout_cnt <= 32'd0;
            timeout_flag <= 1'b0;
        end else if(to_cnt_en) begin
            if(byte_rx_done) begin
                timeout_cnt <= 32'd0; // 每收到一个字节，复位计时�?
                timeout_flag <= 1'b0;
            end else if(timeout_cnt >= TIMEOUT) begin
                timeout_flag <= 1'b1; // 达到超时阈�??
            end else begin
                timeout_cnt <= timeout_cnt + 1'b1;
            end
        end else begin
            timeout_cnt <= 32'd0;
            timeout_flag <= 1'b0;
        end
    end

    // --- 4. 多字节拼接状态机 ---
    localparam S_IDLE = 2'd0;
    localparam S_WAIT = 2'd1;
    localparam S_DONE = 2'd2;

    always@(posedge Clk or negedge Rst_n) begin
        if(!Rst_n) begin
            data <= 0;
            data_r <= 0;
            state <= S_IDLE;
            cnt <= 0;
            Rx_Done <= 0;
        end else begin
            case(state)
                S_IDLE: begin
                    Rx_Done <= 0;
                    cnt <= 0;
                    if(byte_rx_done) begin
                        if(DATA_WIDTH == 8) begin // 特殊处理 8�?
                            data <= byte_data;
                            Rx_Done <= 1'b1;
                        end else begin
                            cnt <= 9'd8;
                            if(MSB_FIRST) 
                                data_r <= byte_data; // 高位模式暂存
                            else 
                                data_r <= byte_data; // 低位模式暂存
                            state <= S_WAIT;
                        end
                    end
                end

                S_WAIT: begin
                    if(timeout_flag) begin // 如果超时，强制输出当前已收到�?
                        data <= data_r;
                        Rx_Done <= 1'b1;
                        state <= S_IDLE;
                    end else if(byte_rx_done) begin
                        cnt <= cnt + 9'd8;
                        if(MSB_FIRST)
                            data_r <= (data_r << 8) | byte_data; // 高位左移
                        else
                            data_r <= data_r | (byte_data << cnt); // 低位右移拼接
                        
                        if(cnt + 9'd8 >= DATA_WIDTH) state <= S_DONE;
                        else state <= S_WAIT;
                    end
                end

                S_DONE: begin
                    data <= data_r;
                    Rx_Done <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule