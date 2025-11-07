LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

ENTITY uart_tx IS
  GENERIC (
    G_CLK_FREQ  : INTEGER := 20_000_000; -- 20 MHz
    G_BAUD_RATE : INTEGER := 9600      -- 9600 Baud
  );
  PORT (
    i_clk       : IN  STD_LOGIC;
    i_reset_n   : IN  STD_LOGIC; -- นำพอร์ต Reset กลับมา
    i_tx_start  : IN  STD_LOGIC;
    i_tx_data   : IN  STD_LOGIC_VECTOR(7 DOWNTO 0);
    o_tx_serial : OUT STD_LOGIC;
    o_tx_busy   : OUT STD_LOGIC
  );
END uart_tx;

ARCHITECTURE logic OF uart_tx IS

  CONSTANT C_CLKS_PER_BIT : INTEGER := G_CLK_FREQ / G_BAUD_RATE;

  TYPE t_state IS (S_IDLE, S_START_BIT, S_DATA_BITS, S_STOP_BIT);
  SIGNAL r_state : t_state := S_IDLE;

  SIGNAL r_clk_counter : INTEGER RANGE 0 TO C_CLKS_PER_BIT := 0;
  SIGNAL r_bit_counter : INTEGER RANGE 0 TO 9 := 0;
  SIGNAL r_tx_buffer   : STD_LOGIC_VECTOR(9 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_tx_busy     : STD_LOGIC := '0';
  SIGNAL r_tx_serial   : STD_LOGIC := '1';

BEGIN

  o_tx_serial <= r_tx_serial;
  o_tx_busy   <= r_tx_busy;

  -- FSM Process
  -- เพิ่ม i_reset_n เข้าไปใน sensitivity list
  PROCESS(i_clk, i_reset_n) 
  BEGIN
    -- เพิ่มเงื่อนไข Reset แบบ Active-High
    IF (i_reset_n = '1') THEN 
      r_state       <= S_IDLE;
      r_clk_counter <= 0;
      r_bit_counter <= 0;
      r_tx_busy     <= '0';
      r_tx_serial   <= '1';
      -- r_tx_buffer ไม่จำเป็นต้อง reset เพราะจะถูกเขียนทับใน S_IDLE
      
    ELSIF rising_edge(i_clk) THEN
      CASE r_state IS
        WHEN S_IDLE =>
          r_tx_serial   <= '1';
          r_tx_busy     <= '0';
          r_clk_counter <= 0;
          r_bit_counter <= 0;
          
          IF (i_tx_start = '1') THEN
            r_tx_buffer <= '1' & i_tx_data & '0'; -- {Stop, Data, Start}
            r_state     <= S_START_BIT;
            r_tx_busy   <= '1';
          END IF;

        WHEN S_START_BIT =>
          r_tx_serial <= r_tx_buffer(0); -- ส่ง Start Bit
          
          IF (r_clk_counter < C_CLKS_PER_BIT - 1) THEN
            r_clk_counter <= r_clk_counter + 1;
          ELSE
            r_clk_counter <= 0;
            r_bit_counter <= r_bit_counter + 1;
            r_state       <= S_DATA_BITS;
          END IF;

        WHEN S_DATA_BITS =>
          r_tx_serial <= r_tx_buffer(r_bit_counter);
          
          IF (r_clk_counter < C_CLKS_PER_BIT - 1) THEN
            r_clk_counter <= r_clk_counter + 1;
          ELSE
            r_clk_counter <= 0;
            r_bit_counter <= r_bit_counter + 1;
            
            IF (r_bit_counter = 9) THEN -- เมื่อนับครบ 9 (bit 0 ถึง 8)
              r_state <= S_STOP_BIT;
            END IF;
          END IF;

        WHEN S_STOP_BIT =>
          r_tx_serial <= r_tx_buffer(9); -- ส่ง Stop Bit
          
          IF (r_clk_counter < C_CLKS_PER_BIT - 1) THEN
            r_clk_counter <= r_clk_counter + 1;
          ELSE
            r_clk_counter <= 0;
            r_state       <= S_IDLE;
          END IF;

      END CASE;
    END IF;
  END PROCESS;

END logic;