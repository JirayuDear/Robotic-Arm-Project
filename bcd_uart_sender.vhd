LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

-- (แก้ไข) Module 7.2: Packet UART Controller
-- ส่ง 9-byte Packet (AA Header + Ultra 2-byte + Servo 6-byte)
ENTITY bcd_uart_sender IS -- <<< (เปลี่ยนชื่อ)
  PORT (
    i_clk           : IN STD_LOGIC; -- 20 MHz
    i_reset_n       : IN STD_LOGIC;
    i_send_trigger  : IN STD_LOGIC; -- สัญญาณ 1 clock pulse บอกให้เริ่มส่ง
    
    -- (ใหม่) Ultrasonic Data (9-bit)
    i_ultrasonic    : IN STD_LOGIC_VECTOR(8 DOWNTO 0); -- <<< (Port ใหม่)
    
    -- (ลบ) BCD Data 3 port ถูกลบออกไป
    
    -- Servo Data (6 bytes, 8-bit scaled)
    i_servo_0       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    i_servo_1       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    i_servo_2       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    i_servo_3       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    i_servo_4       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    i_servo_5       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    
    -- Output
    o_uart_tx_pin   : OUT STD_LOGIC; -- สัญญาณ 1-bit สุดท้ายสำหรับต่อกับ Pin
	 o_tx_busy : OUT STD_LOGIC
	 
  );
END bcd_uart_sender; -- <<< (เปลี่ยนชื่อ)


ARCHITECTURE logic OF bcd_uart_sender IS -- <<< (เปลี่ยนชื่อ)

  -- 1. Instantiate โมดูลพื้นฐาน (uart_tx.vhd)
  COMPONENT uart_tx IS
    GENERIC (
      G_CLK_FREQ  : INTEGER := 20_000_000;
      G_BAUD_RATE : INTEGER := 9600
    );
    PORT (
      i_clk       : IN  STD_LOGIC;
      i_reset_n   : IN  STD_LOGIC;
      i_tx_start  : IN  STD_LOGIC;
      i_tx_data   : IN  STD_LOGIC_VECTOR(7 DOWNTO 0);
      o_tx_serial : OUT STD_LOGIC;
      o_tx_busy   : OUT STD_LOGIC
    );
  END COMPONENT;

  -- 2. (แก้ไข) State Machine (9-byte packet)
  TYPE t_state IS (
    IDLE,
    SEND_HEADER, WAIT_HEADER,
    SEND_ULTRA_H, WAIT_ULTRA_H, -- (ใหม่)
    SEND_ULTRA_L, WAIT_ULTRA_L, -- (ใหม่)
    SEND_S0, WAIT_S0, SEND_S1, WAIT_S1, SEND_S2, WAIT_S2,
    SEND_S3, WAIT_S3, SEND_S4, WAIT_S4, SEND_S5, WAIT_S5
  );
  SIGNAL r_state : t_state := IDLE;

  -- 3. Internal Signals
  SIGNAL r_tx_start : STD_LOGIC := '0';
  SIGNAL r_tx_data  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL w_tx_busy  : STD_LOGIC;
  
  -- (ใหม่) Latch Ultrasonic data
  SIGNAL r_ultrasonic : STD_LOGIC_VECTOR(8 DOWNTO 0) := (OTHERS => '0');
  
  -- Latch Servo data
  SIGNAL r_servo_0  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_servo_1  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_servo_2  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_servo_3  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_servo_4  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
  SIGNAL r_servo_5  : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');

BEGIN

  -- 4. Instantiate the UART transmitter
  U_UART_TX_INST : uart_tx
    PORT MAP (
      i_clk       => i_clk,
      i_reset_n   => i_reset_n,
      i_tx_start  => r_tx_start,
      i_tx_data   => r_tx_data,
      o_tx_serial => o_uart_tx_pin,
      o_tx_busy   => w_tx_busy
    );
	o_tx_busy <= '0' WHEN r_state = IDLE ELSE '1';
  -- 5. (แก้ไข) FSM Process (9-byte packet)
  PROCESS(i_clk, i_reset_n)
  BEGIN
    IF (i_reset_n = '1') THEN
      r_state      <= IDLE;
      r_tx_start   <= '0';
      r_ultrasonic <= (OTHERS => '0'); -- (แก้ไข)
      r_servo_0    <= (OTHERS => '0');
      r_servo_1    <= (OTHERS => '0');
      r_servo_2    <= (OTHERS => '0');
      r_servo_3    <= (OTHERS => '0');
      r_servo_4    <= (OTHERS => '0');
      r_servo_5    <= (OTHERS => '0');
      
    ELSIF rising_edge(i_clk) THEN
      
      r_tx_start <= '0'; -- Default: ปิด r_tx_start

      CASE r_state IS
        WHEN IDLE =>
          IF (i_send_trigger = '1') THEN
            
            -- Latch Ultrasonic value
            r_ultrasonic <= i_ultrasonic; -- (แก้ไข)
            
            -- Latch Servo values
            r_servo_0 <= i_servo_0;
            r_servo_1 <= i_servo_1;
            r_servo_2 <= i_servo_2;
            r_servo_3 <= i_servo_3;
            r_servo_4 <= i_servo_4;
            r_servo_5 <= i_servo_5;
            
            r_state <= SEND_HEADER;
            
          END IF;
          
        -- 1. Send Header Byte (X"AA")
        WHEN SEND_HEADER =>
          r_tx_data  <= X"AA";
          r_tx_start <= '1';
          r_state    <= WAIT_HEADER;
        WHEN WAIT_HEADER =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_ULTRA_H; -- (แก้ไข)
          END IF;

        -- (ใหม่) 2. Send Ultrasonic High Byte
        WHEN SEND_ULTRA_H =>
          r_tx_data  <= "0000000" & r_ultrasonic(8); -- ส่งแค่บิตที่ 9
          r_tx_start <= '1';
          r_state    <= WAIT_ULTRA_H;
        WHEN WAIT_ULTRA_H =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_ULTRA_L;
          END IF;
          
        -- (ใหม่) 3. Send Ultrasonic Low Byte
        WHEN SEND_ULTRA_L =>
          r_tx_data  <= r_ultrasonic(7 DOWNTO 0); -- ส่ง 8 บิตล่าง
          r_tx_start <= '1';
          r_state    <= WAIT_ULTRA_L;
        WHEN WAIT_ULTRA_L =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S0; -- (แก้ไข)
          END IF;

        -- 4. Send Servo 0 (Scaled)
        WHEN SEND_S0 =>
          r_tx_data  <= r_servo_0;
          r_tx_start <= '1';
          r_state    <= WAIT_S0;
        WHEN WAIT_S0 =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S1;
          END IF;

        -- 5. Send Servo 1 (Scaled)
        WHEN SEND_S1 =>
          r_tx_data  <= r_servo_1;
          r_tx_start <= '1';
          r_state    <= WAIT_S1;
        WHEN WAIT_S1 =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S2;
          END IF;
          
        -- 6. Send Servo 2 (Scaled)
        WHEN SEND_S2 =>
          r_tx_data  <= r_servo_2;
          r_tx_start <= '1';
          r_state    <= WAIT_S2;
        WHEN WAIT_S2 =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S3;
          END IF;

        -- 7. Send Servo 3 (Scaled)
        WHEN SEND_S3 =>
          r_tx_data  <= r_servo_3;
          r_tx_start <= '1';
          r_state    <= WAIT_S3;
        WHEN WAIT_S3 =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S4;
          END IF;
          
        -- 8. Send Servo 4 (Scaled)
        WHEN SEND_S4 =>
          r_tx_data  <= r_servo_4;
          r_tx_start <= '1';
          r_state    <= WAIT_S4;
        WHEN WAIT_S4 =>
          IF (w_tx_busy = '0') THEN r_state <= SEND_S5;
          END IF;
          
        -- 9. Send Servo 5 (Scaled)
        WHEN SEND_S5 =>
          r_tx_data  <= r_servo_5;
          r_tx_start <= '1';
          r_state    <= WAIT_S5;
        WHEN WAIT_S5 =>
          IF (w_tx_busy = '0') THEN r_state <= IDLE;
          END IF; 

      END CASE;
    END IF;
  END PROCESS;

END logic;