LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

-- โมดูลนี้รับข้อมูล Serial 9600 Baud และแปลงเป็น Parallel 8 บิต
ENTITY uart_rx IS
    Port ( 
        clk         : in  STD_LOGIC;
        rx_pin      : in  STD_LOGIC;     -- เดิม: i_rx_serial
        data_out    : out STD_LOGIC_VECTOR (7 downto 0); -- เดิม: o_data
        data_valid  : out STD_LOGIC;     -- เดิม: o_rx_dv
        reset_in    : in  STD_LOGIC      -- ✅ เพิ่มพอร์ต reset
    ); -- ✅ แก้ไข: ลบเครื่องหมาย Colon ออก
END ENTITY uart_rx;

ARCHITECTURE Behavioral OF uart_rx IS
    -- Constants (Assumes 20MHz clock)
    CONSTANT CLK_FREQ     : INTEGER := 20000000;
    CONSTANT BAUD_RATE    : INTEGER := 9600;
    CONSTANT CLKS_PER_BIT : INTEGER := CLK_FREQ / BAUD_RATE;  -- 2083
    CONSTANT HALF_BIT     : INTEGER := CLKS_PER_BIT / 2;      -- 1041

    -- FSM States
    TYPE state_t IS (S_IDLE, S_START_BIT, S_DATA_BITS, S_STOP_BIT, S_CLEANUP);
    SIGNAL r_state : state_t := S_IDLE;

    -- Internal Signals
    SIGNAL r_clk_counter : INTEGER RANGE 0 TO CLKS_PER_BIT := 0;
    SIGNAL r_bit_counter : INTEGER RANGE 0 TO 7 := 0;
    SIGNAL r_rx_buffer   : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    SIGNAL r_rx_dv       : STD_LOGIC := '0';
    SIGNAL r_data_out    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');

BEGIN
    -- ต่อ output
    data_valid <= r_rx_dv;
    data_out   <= r_data_out;

    -- FSM Process
    -- ✅ แก้ไข: ใช้ reset_in ใน sensitivity list
    PROCESS(clk, reset_in) 
    BEGIN
        IF reset_in = '1' THEN -- Active High Reset
            r_state       <= S_IDLE;
            r_clk_counter <= 0;
            r_bit_counter <= 0;
            r_rx_dv       <= '0';
        ELSIF rising_edge(clk) THEN
            r_rx_dv <= '0'; -- Default

            CASE r_state IS
                WHEN S_IDLE =>
                    r_clk_counter <= 0;
                    r_bit_counter <= 0;
                    IF rx_pin = '0' THEN -- ตรวจจับ Start bit
                        r_state <= S_START_BIT;
                    END IF;
                    
                WHEN S_START_BIT => -- รอครึ่งบิตเพื่อ sample ตรงกลาง
                    IF r_clk_counter = HALF_BIT THEN
                        IF rx_pin = '0' THEN -- ถ้ายังเป็น 0 = ของจริง
                            r_clk_counter <= 0;
                            r_state       <= S_DATA_BITS;
                        ELSE
                            r_state <= S_IDLE; -- สัญญาณรบกวน
                        END IF;
                    ELSE
                        r_clk_counter <= r_clk_counter + 1;
                    END IF;
                    
                WHEN S_DATA_BITS => -- รอ 1 บิตเต็ม แล้ว sample
                    IF r_clk_counter < CLKS_PER_BIT - 1 THEN
                        r_clk_counter <= r_clk_counter + 1;
                    ELSE
                        r_clk_counter <= 0;
                        r_rx_buffer(r_bit_counter) <= rx_pin; -- เก็บข้อมูล
                        
                        IF r_bit_counter = 7 THEN -- ถ้าครบ 8 บิต (0-7)
                            r_state       <= S_STOP_BIT;
                            r_bit_counter <= 0; -- Reset counter
                        ELSE
                            r_bit_counter <= r_bit_counter + 1;
                        END IF;
                    END IF;
                    
                WHEN S_STOP_BIT => -- รอ 1 บิตเต็ม แล้วเช็ค Stop bit
                    IF r_clk_counter < CLKS_PER_BIT - 1 THEN
                        r_clk_counter <= r_clk_counter + 1;
                    ELSE
                        r_clk_counter <= 0;
                        r_state       <= S_CLEANUP;
                        IF rx_pin = '1' THEN -- ถ้า Stop bit เป็น 1
                            r_data_out <= r_rx_buffer;
                            r_rx_dv    <= '1'; -- ส่งสัญญาณ Data Valid!
                        END IF;
                    END IF;

                WHEN S_CLEANUP =>
                    r_state <= S_IDLE;
            END CASE;
        END IF;
    END PROCESS;

END ARCHITECTURE;