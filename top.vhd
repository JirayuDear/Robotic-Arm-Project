--------------------------------------------------------------------------------
--
--  FileName:     robotic_arm_top_direct_pwm.vhd (6-Servo Version)
--  Description:  Top-level VHDL file for 6-axis robotic arm
--                using DIRECT PWM generation from FPGA.
--                (Combines Module 2: Control Logic and Module 3: PWM Gen)
--  FPGA Clock:   20 MHz (C_SYSTEM_CLOCK_HZ)
--
--------------------------------------------------------------------------------
LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

--==============================================================================
-- ENTITY (ไฟล์หลัก)
--==============================================================================
ENTITY robotic_arm_top IS 
  PORT(
    -- Global Inputs
    clk_main : IN STD_LOGIC;  -- Main system clock (MUST BE 20MHz)
    reset_n  : IN STD_LOGIC;  -- Active-high reset button
	 
	 btn_scan : IN STD_LOGIC;
	 btn_auto : IN STD_LOGIC;
    
    -- Inputs from 6-axis Digital Joystick (12 buttons)
    joystick_btns : IN STD_LOGIC_VECTOR(11 DOWNTO 0);
	 
	 ultrasonic_dist_in : IN STD_LOGIC_VECTOR(8 DOWNTO 0);
	 ultrasonic_data_valid : IN STD_LOGIC;
	 
    buzzer_out : OUT STD_LOGIC;
    -- Outputs to 6 Servos (DIRECT PWM)
    pwm_servo_out : OUT STD_LOGIC_VECTOR(5 DOWNTO 0);
    
    leds_out : OUT STD_LOGIC_VECTOR(7 DOWNTO 0);
	 segment_out : OUT STD_LOGIC_VECTOR(6 DOWNTO 0);
	 
	 uart_tx_out : OUT STD_LOGIC
  );
END robotic_arm_top ;

--==============================================================================
-- ARCHITECTURE
--==============================================================================
ARCHITECTURE logic OF robotic_arm_top IS

  --============================================================================
  -- COMPONENT DECLARATIONS (โมดูล 1: Debouncer ที่คุณหามา)
  --============================================================================
  COMPONENT debounce IS
    GENERIC(
      CLK_FREQ      : INTEGER := 20_000_000;
      DEBOUNCE_TIME : INTEGER := 10
    );
    PORT(
      clk         : IN  STD_LOGIC;
      reset_n     : IN  STD_LOGIC;
      button_in   : IN  STD_LOGIC;
      button_out  : OUT STD_LOGIC
    );
  END COMPONENT;
  
  COMPONENT BCD_converter IS
  PORT(
		distance_input : in  STD_LOGIC_VECTOR (8 downto 0);
      hundreds : out  STD_LOGIC_VECTOR (3 downto 0);
      tens : out  STD_LOGIC_VECTOR (3 downto 0);
      unit : out  STD_LOGIC_VECTOR (3 downto 0)
  );
  END COMPONENT;

	COMPONENT bcd_uart_sender IS
    PORT (
      i_clk           : IN STD_LOGIC;
      i_reset_n       : IN STD_LOGIC;
      i_send_trigger  : IN STD_LOGIC;
      i_ultrasonic    : IN STD_LOGIC_VECTOR(8 DOWNTO 0);
      i_servo_0       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      i_servo_1       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      i_servo_2       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      i_servo_3       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      i_servo_4       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      i_servo_5       : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      o_uart_tx_pin   : OUT STD_LOGIC;
		o_tx_busy : OUT STD_LOGIC
    );
  END COMPONENT;
  --============================================================================
  -- CONSTANTS for 20MHz Clock
  --============================================================================
  -- 1. PWM Period
  CONSTANT C_PWM_PERIOD_COUNT : INTEGER := 399999; 

  -- 2a. Servo Pulse Widths (Standard - MG966R)
  CONSTANT C_SERVO_STD_MIN_PULSE : INTEGER := 15_000;  
  CONSTANT C_SERVO_STD_MID_PULSE : INTEGER := 30_000;  
  CONSTANT C_SERVO_STD_MAX_PULSE : INTEGER := 65_000;  

  -- 2b. Servo Pulse Widths (Wide Range - DS3235SG)
  CONSTANT C_SERVO_DS3_MIN_PULSE : INTEGER := 0;  
  CONSTANT C_SERVO_DS3_MID_PULSE : INTEGER := 30_000;  
  CONSTANT C_SERVO_DS3_MAX_PULSE : INTEGER := 90_000;  

  -- 3. Button Jog Speed
  CONSTANT C_JOG_SPEED_COUNT : INTEGER := 200_000;  -- (10ms)
  
  CONSTANT C_AUTO_MOVE_WAIT_LONG  : INTEGER := 300; -- (200 * 10ms = 2 วินาที สำหรับรอแขนขยับ)
  CONSTANT C_AUTO_MOVE_WAIT_SHORT : INTEGER := 200;  -- (50 * 10ms = 0.5 วินาที สำหรับรอกริปเปอร์)

  CONSTANT C_OBJECT_DIST_THRESH : INTEGER := 13;

  CONSTANT C_GRIPPER_OPEN   : INTEGER := C_SERVO_DS3_MIN_PULSE;
  CONSTANT C_GRIPPER_CLOSED : INTEGER := C_SERVO_DS3_MAX_PULSE;
  
  --============================================================================
  -- INTERNAL SIGNALS (สายไฟภายใน)
  --============================================================================
  
  SIGNAL debounced_btns_s : STD_LOGIC_VECTOR(11 DOWNTO 0);

  TYPE t_servo_pos_array IS ARRAY (5 DOWNTO 0) OF INTEGER RANGE C_SERVO_DS3_MIN_PULSE TO C_SERVO_DS3_MAX_PULSE;
  
  CONSTANT C_POS_RESET : t_servo_pos_array := (
      5 => C_SERVO_DS3_MIN_PULSE,         -- Gripper
      4 => C_SERVO_STD_MID_PULSE,
      3 => C_SERVO_STD_MID_PULSE,
      2 => C_SERVO_DS3_MID_PULSE,
      1 => C_SERVO_STD_MIN_PULSE,  -- (ตำแหน่ง Reset เดิม)
      0 => 31500
  );

  CONSTANT C_POS_1 : t_servo_pos_array := (
      5 => C_SERVO_DS3_MAX_PULSE,         -- Gripper
      4 => C_SERVO_STD_MID_PULSE,  -- (ตัวอย่าง: ตำแหน่งสแกน 1)
      3 => 36000,
      2 => 20000,
      1 => 34000,
      0 => 43000
  );
  
  CONSTANT C_POS_2 : t_servo_pos_array := (
      5 => C_SERVO_DS3_MAX_PULSE,         -- Gripper
      4 => C_SERVO_STD_MID_PULSE,  -- (ตัวอย่าง: ตำแหน่งสแกน 2)
      3 => 36000,
      2 => 20000,
      1 => 34000,
      0 => 23000
  );
  
    CONSTANT C_POS_1_GRIP : t_servo_pos_array := (
      5 => C_SERVO_DS3_MAX_PULSE,         -- Gripper
      4 => C_SERVO_STD_MID_PULSE,  -- (ตัวอย่าง: ตำแหน่งสแกน 1)
      3 => 24000,
      2 => 25000,
      1 => C_SERVO_STD_MIN_PULSE,
      0 => 42000
  );
  
  CONSTANT C_POS_2_GRIP : t_servo_pos_array := (
      5 => C_SERVO_DS3_MAX_PULSE,         -- Gripper
      4 => C_SERVO_STD_MID_PULSE,  -- (ตัวอย่าง: ตำแหน่งสแกน 2)
      3 => 24000,
      2 => 25000,
      1 => C_SERVO_STD_MIN_PULSE,
      0 => 21000
  );

  -- 5. สร้าง TYPE สำหรับ State Machine (มี 10 States)
  TYPE t_auto_move_state IS (
      STATE_IDLE,           -- 0: บังคับเอง
      -- Sequence 1 (Scan)
      STATE_1_GOTO_POS1,    -- 1: สั่งไป Pos1
      STATE_1_WAIT_POS1,    -- 2: รอถึง Pos1 (แล้วอ่านค่า)
      STATE_1_WAIT_POS2,    -- 3: รอถึง Pos2 (แล้วอ่านค่า/เทียบ)
      STATE_1_WAIT_RESET,   -- 4: รอกลับถึง Reset
      -- Sequence 2 (Pick)
      STATE_2_CHECK,        -- 5: เช็คว่ามีของไหม (ถ้ามี ไปต่อ)
      STATE_2_WAIT_PICK,    -- 6: รอถึงจุดหยิบ
      STATE_2_WAIT_GRIP,    -- 7: รอกริปเปอร์หนีบ
      STATE_2_WAIT_RESET,   -- 8: รอกลับถึง Reset (พร้อมของ)
      STATE_2_WAIT_RELEASE  -- 9: รอกริปเปอร์ปล่อยของ
  );
  
  CONSTANT BUTTON_PRESSED : STD_LOGIC := '0';

  SIGNAL s_servo_pos_buffer : t_servo_pos_array := C_POS_RESET;
  SIGNAL s_servo_positions  : t_servo_pos_array := C_POS_RESET;
  
  
  SIGNAL s_bcd_hundreds : STD_LOGIC_VECTOR(3 DOWNTO 0);
  SIGNAL s_bcd_tens     : STD_LOGIC_VECTOR(3 DOWNTO 0);
  SIGNAL s_bcd_unit     : STD_LOGIC_VECTOR(3 DOWNTO 0);
  SIGNAL s_prox_alert   : STD_LOGIC;

  -- (ใหม่) Signals สำหรับ Latch ค่า Ultrasonic 
  SIGNAL s_data_valid_sync1 : STD_LOGIC := '0';
  SIGNAL s_data_valid_sync2 : STD_LOGIC := '0';
  SIGNAL s_data_valid_rising: STD_LOGIC := '0';
  SIGNAL s_latched_distance : STD_LOGIC_VECTOR(8 DOWNTO 0) := (others => '0');
  SIGNAL s_dist_in_sync: STD_LOGIC_VECTOR(8 DOWNTO 0);
  
  SIGNAL s_servo_0_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  SIGNAL s_servo_1_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  SIGNAL s_servo_2_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  SIGNAL s_servo_3_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  SIGNAL s_servo_4_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  SIGNAL s_servo_5_8bit : STD_LOGIC_VECTOR(7 DOWNTO 0);
  
  SIGNAL s_uart_trigger_count : INTEGER RANGE 0 TO 666666 := 0; -- (20MHz / 30Hz)
  SIGNAL s_uart_send_trigger  : STD_LOGIC := '0';
  SIGNAL s_uart_packet_busy : STD_LOGIC;
  
  SIGNAL s_auto_move_state : t_auto_move_state := STATE_IDLE;
  SIGNAL s_7seg_pattern    : STD_LOGIC_VECTOR(6 DOWNTO 0) := "1000000"; -- '0'
  
  -- Signal สำหรับ "จำ" ว่าของอยู่ไหน (0=ไม่มี, 1=ที่Pos1, 2=ที่Pos2)
  SIGNAL s_object_location : INTEGER RANGE 0 TO 2 := 0;
  
  -- Signals สำหรับ Debug (ดูค่าระยะที่วัดได้)
  SIGNAL s_dist_at_pos1    : INTEGER RANGE 0 TO 511 := 0;
  SIGNAL s_dist_at_pos2    : INTEGER RANGE 0 TO 511 := 0;

BEGIN

  s_servo_0_8bit <= std_logic_vector(to_unsigned(s_servo_positions(0), 17)(16 downto 9));
  s_servo_1_8bit <= std_logic_vector(to_unsigned(s_servo_positions(1), 17)(16 downto 9));
  s_servo_2_8bit <= std_logic_vector(to_unsigned(s_servo_positions(2), 17)(16 downto 9));
  s_servo_3_8bit <= std_logic_vector(to_unsigned(s_servo_positions(3), 17)(16 downto 9));
  s_servo_4_8bit <= std_logic_vector(to_unsigned(s_servo_positions(4), 17)(16 downto 9));
  s_servo_5_8bit <= std_logic_vector(to_unsigned(s_servo_positions(5), 17)(16 downto 9));

  --============================================================================
  -- MODULE 1: Instantiate Debouncer (x12)
  --============================================================================
  GEN_DEBOUNCERS : FOR i IN 0 TO 11 GENERATE
    U_Debounce_Inst : debounce
      GENERIC MAP(
        CLK_FREQ      => 20_000_000,
        DEBOUNCE_TIME => 10
      )
      PORT MAP(
        clk         => clk_main,
        reset_n     => reset_n,
        button_in   => joystick_btns(i),
        button_out  => debounced_btns_s(i)
      );
  END GENERATE GEN_DEBOUNCERS;
  
UART_EVENT_TRIGGER_PROC : PROCESS(clk_main, reset_n)
    -- ตัวแปรสำหรับ "จำ" ค่าล่าสุดที่ส่งสำเร็จ
    VARIABLE v_last_sent_ultra : STD_LOGIC_VECTOR(8 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s0    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s1    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s2    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s3    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s4    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    VARIABLE v_last_sent_s5    : STD_LOGIC_VECTOR(7 DOWNTO 0) := (OTHERS => '0');
    
    -- "ธง" สำหรับจำว่ามีข้อมูลใหม่รอส่ง
    VARIABLE v_send_pending : BOOLEAN := FALSE; 
  BEGIN
    IF (reset_n = '1') THEN
      s_uart_send_trigger <= '0';
      v_send_pending      := FALSE;
      v_last_sent_ultra   := (OTHERS => '0');
      v_last_sent_s0      := (OTHERS => '0');
      v_last_sent_s1      := (OTHERS => '0');
      v_last_sent_s2      := (OTHERS => '0');
      v_last_sent_s3      := (OTHERS => '0');
      v_last_sent_s4      := (OTHERS => '0');
      v_last_sent_s5      := (OTHERS => '0');

    ELSIF rising_edge(clk_main) THEN
      -- 1. ปิด Trigger เป็นค่าเริ่มต้น
      s_uart_send_trigger <= '0'; 

      -- 2. ตรวจสอบว่ามี "ข้อมูลใหม่" (ที่ไม่ตรงกับที่เคยส่ง) หรือไม่
      IF (s_latched_distance /= v_last_sent_ultra) OR
         (s_servo_0_8bit /= v_last_sent_s0) OR
         (s_servo_1_8bit /= v_last_sent_s1) OR
         (s_servo_2_8bit /= v_last_sent_s2) OR
         (s_servo_3_8bit /= v_last_sent_s3) OR
         (s_servo_4_8bit /= v_last_sent_s4) OR
         (s_servo_5_8bit /= v_last_sent_s5) THEN
        
         -- ถ้ามีข้อมูลใหม่ ให้ยกธง "รอส่ง"
         v_send_pending := TRUE;
      END IF;

      -- 3. ตรวจสอบว่า "มีข้อมูลรอส่ง" และ "UART ว่าง" หรือไม่
      IF v_send_pending AND (s_uart_packet_busy = '0') THEN
        
        -- ถ้าใช่: สั่งยิง Trigger!
        s_uart_send_trigger <= '1';
        
        -- เอาธงลง (ส่งสำเร็จแล้ว)
        v_send_pending := FALSE;
        
        -- "จำ" ค่าล่าสุดที่เพิ่งส่งไป
        v_last_sent_ultra := s_latched_distance;
        v_last_sent_s0    := s_servo_0_8bit;
        v_last_sent_s1    := s_servo_1_8bit;
        v_last_sent_s2    := s_servo_2_8bit;
        v_last_sent_s3    := s_servo_3_8bit;
        v_last_sent_s4    := s_servo_4_8bit;
        v_last_sent_s5    := s_servo_5_8bit;
      END IF;
      
    END IF;
  END PROCESS;

--============================================================================
  -- MODULE 2 (Control) + MODULE 3 (PWM)
  --============================================================================  
SERVO_CONTROL_AND_PWM_PROCESS : PROCESS(clk_main, reset_n)
    VARIABLE v_pwm_counter   : INTEGER RANGE 0 TO C_PWM_PERIOD_COUNT := 0;
    VARIABLE v_jog_counter   : INTEGER RANGE 0 TO C_JOG_SPEED_COUNT := 0;
    VARIABLE v_servo_pos_next: t_servo_pos_array;
    VARIABLE i               : INTEGER;
    VARIABLE v_auto_move_state : t_auto_move_state := STATE_IDLE;
    VARIABLE v_auto_move_timer : INTEGER RANGE 0 TO C_AUTO_MOVE_WAIT_LONG := 0; 
    VARIABLE v_dist_1 : INTEGER RANGE 0 TO 511 := 0;
    VARIABLE v_dist_2 : INTEGER RANGE 0 TO 511 := 0;
    VARIABLE v_obj1_present : BOOLEAN := FALSE;
    VARIABLE v_obj2_present : BOOLEAN := FALSE;
    VARIABLE v_btn_scan_prev : STD_LOGIC := '0';
    VARIABLE v_btn_auto_prev : STD_LOGIC := '0';
    VARIABLE v_scan_trigger : STD_LOGIC := '0';
    VARIABLE v_auto_trigger : STD_LOGIC := '0';
  BEGIN
    
    -- 1. Asynchronous Reset Logic (ทำงานทันทีเมื่อ reset_n = '1')
    IF (reset_n = '1') THEN
      v_pwm_counter := 0;
      v_jog_counter := 0;
      
      -- กลับตำแหน่ง Reset
      s_servo_positions  <= C_POS_RESET;
      s_servo_pos_buffer <= C_POS_RESET;
      
      -- Reset State Machine และ Memory
      v_auto_move_state    := STATE_IDLE;
      s_auto_move_state    <= STATE_IDLE;
      v_auto_move_timer    := 0;
      s_object_location    <= 0; -- ล้าง memory
      s_dist_at_pos1       <= 0;
      s_dist_at_pos2       <= 0;
      v_btn_scan_prev := '0';
      v_btn_auto_prev := '0';
      
      pwm_servo_out <= (OTHERS => '0');

    -- 2. Normal Operation (ทำงานเมื่อมีขอบขาขึ้นของ Clock)
    ELSIF rising_edge(clk_main) THEN
        -- 1. PWM counter (always update)
        IF (v_pwm_counter >= C_PWM_PERIOD_COUNT) THEN
          v_pwm_counter := 0;
        ELSE
          v_pwm_counter := v_pwm_counter + 1;
        END IF;

        -- 2. Commit Buffer (At start of new cycle)
        IF (v_pwm_counter = 0) THEN
          s_servo_positions <= s_servo_pos_buffer;
        END IF;

        -- ----------------------------
        -- 3. Jog logic + State Machine (Runs every 10ms)
        -- ----------------------------
        IF (v_jog_counter >= C_JOG_SPEED_COUNT) THEN
          v_jog_counter := 0;
          v_servo_pos_next := s_servo_pos_buffer; -- ดึงค่าปัจจุบันมาเตรีย
			 v_scan_trigger := '0';
			 v_auto_trigger := '0';

          -- ตรวจจับขอบขาขึ้น (กดปุ่ม '0' -> '1')
          -- (สมมติว่าปุ่ม Debounce บนบอร์ดแล้ว)
          IF (btn_scan = '1' AND v_btn_scan_prev = '0') THEN
            v_scan_trigger := '1'; -- สั่งยิง!
          END IF;
          v_btn_scan_prev := btn_scan; -- อัปเดตค่าเก่า

          IF (btn_auto = '1' AND v_btn_auto_prev = '0') THEN
            v_auto_trigger := '1'; -- สั่งยิง!
          END IF;
          v_btn_auto_prev := btn_auto; -- อัปเดตค่าเก่า
            
          -- (ตรรกะ Cancel ถูกย้ายไปที่ Global Reset 'reset_n' แล้ว)
            
          CASE v_auto_move_state IS

            -- ===================================
            -- STATE 0: IDLE (บังคับเอง)
            -- ===================================
            WHEN STATE_IDLE =>
              s_auto_move_state <= STATE_IDLE;
              
              -- ตรวจสอบปุ่ม START (Mode 1) (ปุ่ม Scan)
              IF (v_scan_trigger = '1') THEN
                s_object_location <= 0; -- ล้าง memory ก่อนเริ่ม
                v_auto_move_state := STATE_1_GOTO_POS1;
                
              -- ตรวจสอบปุ่ม START (Mode 2) (ปุ่ม Auto)
              ELSIF (v_auto_trigger = '1') THEN
                v_auto_move_state := STATE_2_CHECK;
                
              -- ถ้าไม่กดปุ่ม Auto: ทำ Manual Jog (ใช้ 12 ปุ่ม)
              ELSE
                
                -- servo 5 (WIDE) - (ปุ่ม 10, 11)
                IF (debounced_btns_s(10) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(5) + 1000 > C_SERVO_DS3_MAX_PULSE) THEN
                    v_servo_pos_next(5) := C_SERVO_DS3_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(5) := v_servo_pos_next(5) + 1000;
                  END IF;
                ELSIF (debounced_btns_s(11) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(5) - 1000 < C_SERVO_DS3_MIN_PULSE) THEN
                    v_servo_pos_next(5) := C_SERVO_DS3_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(5) := v_servo_pos_next(5)-1000;
                  END IF;
                END IF;
                
                -- servo 1 (Standard) - (ปุ่ม 0, 1)
                IF (debounced_btns_s(0) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(1) + 150 > C_SERVO_STD_MAX_PULSE) THEN
                    v_servo_pos_next(1) := C_SERVO_STD_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(1) := v_servo_pos_next(1) + 150;
                  END IF;
                ELSIF (debounced_btns_s(1) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(1) - 150 < C_SERVO_STD_MIN_PULSE) THEN
                    v_servo_pos_next(1) := C_SERVO_STD_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(1) := v_servo_pos_next(1) - 150;
                  END IF;
                END IF;

                -- servo 0 (Wide) - (ปุ่ม 2, 3)
                IF (debounced_btns_s(2) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(0) + 100 > C_SERVO_DS3_MAX_PULSE) THEN
                    v_servo_pos_next(0) := C_SERVO_DS3_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(0) := v_servo_pos_next(0) + 100;
                  END IF;
                ELSIF (debounced_btns_s(3) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(0) - 100 < C_SERVO_DS3_MIN_PULSE) THEN
                    v_servo_pos_next(0) := C_SERVO_DS3_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(0) := v_servo_pos_next(0) - 100;
                  END IF;
                END IF;

                -- servo 2 (Wide) - (ปุ่ม 4, 5)
                IF (debounced_btns_s(4) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(2) + 100 > C_SERVO_DS3_MAX_PULSE) THEN
                    v_servo_pos_next(2) := C_SERVO_DS3_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(2) := v_servo_pos_next(2) + 100;
                  END IF;
                ELSIF (debounced_btns_s(5) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(2) - 100 < C_SERVO_DS3_MIN_PULSE) THEN
                    v_servo_pos_next(2) := C_SERVO_DS3_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(2) := v_servo_pos_next(2) - 100;
                  END IF;
                END IF;

                -- servo 4 (Standard) - (ปุ่ม 6, 7)
                IF (debounced_btns_s(6) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(4) + 100 > C_SERVO_STD_MAX_PULSE) THEN
                    v_servo_pos_next(4) := C_SERVO_STD_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(4) := v_servo_pos_next(4) + 100;
                  END IF;
                ELSIF (debounced_btns_s(7) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(4) - 100 < C_SERVO_STD_MIN_PULSE) THEN
                    v_servo_pos_next(4) := C_SERVO_STD_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(4) := v_servo_pos_next(4) - 100;
                  END IF;
                END IF;

                -- servo 3 (Standard) - (ปุ่ม 8, 9)
                IF (debounced_btns_s(8) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(3) + 100 > C_SERVO_STD_MAX_PULSE) THEN
                    v_servo_pos_next(3) := C_SERVO_STD_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(3) := v_servo_pos_next(3) + 100;
                  END IF;
                ELSIF (debounced_btns_s(9) = BUTTON_PRESSED) THEN
                  IF (v_servo_pos_next(3) - 100 < C_SERVO_STD_MIN_PULSE) THEN
                    v_servo_pos_next(3) := C_SERVO_STD_MIN_PULSE;
                  ELSE
                    v_servo_pos_next(3) := v_servo_pos_next(3) - 100;
                  END IF;
                END IF;
                
              END IF; -- End of IF (s_btn_scan...


            -- ===================================
            -- SEQUENCE 1: SCANNING
            -- ===================================

            -- STATE 1: สั่งไป Pos1
            WHEN STATE_1_GOTO_POS1 =>
              s_auto_move_state <= STATE_1_GOTO_POS1;
              v_servo_pos_next := C_POS_1; -- สั่งขยับ
              v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- ตั้งเวลา 2 วิ
              v_auto_move_state := STATE_1_WAIT_POS1; -- ไป State ต่อไป

            -- STATE 2: รอแขนไปถึง Pos1 (2 วินาที)
            WHEN STATE_1_WAIT_POS1 =>
              s_auto_move_state <= STATE_1_WAIT_POS1;
              IF (v_auto_move_timer = 0) THEN
                -- เวลาหมด: อ่านค่า Ultrasonic
                v_dist_1 := to_integer(unsigned(s_latched_distance));
                s_dist_at_pos1 <= v_dist_1; -- (สำหรับ Debug)
                
                v_servo_pos_next := C_POS_2;
                v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- ตั้งเวลา 2 วิ
                v_auto_move_state := STATE_1_WAIT_POS2;
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
              END IF;

            -- STATE 3: รอแขนไปถึง Pos2 (2 วินาที)
            WHEN STATE_1_WAIT_POS2 =>
              s_auto_move_state <= STATE_1_WAIT_POS2;
              IF (v_auto_move_timer = 0) THEN
                -- เวลาหมด: อ่านค่า Ultrasonic
                v_dist_2 := to_integer(unsigned(s_latched_distance));
                s_dist_at_pos2 <= v_dist_2; -- (สำหรับ Debug)

                -- *** ตรรกะการตัดสินใจ ***
               v_obj1_present := (v_dist_1 < C_OBJECT_DIST_THRESH) AND (v_dist_1 > 0);
              v_obj2_present := (v_dist_2 < C_OBJECT_DIST_THRESH) AND (v_dist_2 > 0);

              IF (v_obj1_present AND v_obj2_present) THEN
                 -- ถ้ามีของทั้ง 2 ที่: ให้เลือกอันที่ "ใกล้กว่า" (ค่าน้อยกว่า)
                 IF (v_dist_1 <= v_dist_2) THEN
                    s_object_location <= 1;
                 ELSE
                    s_object_location <= 2;
                 END IF;
              ELSIF (v_obj1_present) THEN
                 s_object_location <= 1; -- มีแค่ที่ POS_1
              ELSIF (v_obj2_present) THEN
                 s_object_location <= 2; -- มีแค่ที่ POS_2
              ELSE
                 s_object_location <= 0; -- ไม่มีของ
              END IF;
                
                -- สั่งกลับ Reset
                v_servo_pos_next := C_POS_RESET;
                v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- ตั้งเวลา 2 วิ
                v_auto_move_state := STATE_1_WAIT_RESET;
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
              END IF;

            -- STATE 4: รอกลับถึง Reset (2 วินาที)
            WHEN STATE_1_WAIT_RESET =>
              s_auto_move_state <= STATE_1_WAIT_RESET;
              IF (v_auto_move_timer = 0) THEN
                v_auto_move_state := STATE_IDLE; -- สแกนเสร็จแล้ว!
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
              END IF;

            -- ===================================
            -- SEQUENCE 2: PICKUP
            -- ===================================

            -- STATE 5: เช็ค Memory
            WHEN STATE_2_CHECK =>
              s_auto_move_state <= STATE_2_CHECK;
              IF (s_object_location = 1) THEN -- "เจอของที่ Pos1"
                v_servo_pos_next := C_POS_1;
                v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- 2 วิ
                v_auto_move_state := STATE_2_WAIT_PICK;
              ELSIF (s_object_location = 2) THEN -- "เจอของที่ Pos2"
                v_servo_pos_next := C_POS_2;
                v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- 2 วิ
                v_auto_move_state := STATE_2_WAIT_PICK;
              ELSE -- "ไม่มีของ"
                v_auto_move_state := STATE_IDLE;
              END IF;

            -- STATE 6: รอถึงจุดหยิบ (2 วินาที)
          WHEN STATE_2_WAIT_PICK =>
            s_auto_move_state <= STATE_2_WAIT_PICK;

            -- [แก้ไข] นี่คือ Logic ที่คุณขอครับ
            -- v_auto_move_timer เริ่มที่ 300 (C_AUTO_MOVE_WAIT_LONG)
            
            IF (v_auto_move_timer = 100) THEN
              -- 1. เมื่อเวลาเหลือ 100 (คือรอมา 2 วินาทีแล้ว)
              --    สั่ง "ค่อยๆ ขยับ" ไปที่ตำแหน่ง GRIP
              IF (s_object_location = 1) THEN
                 v_servo_pos_next := C_POS_1_GRIP;
              ELSE -- (s_object_location = 2)
                 v_servo_pos_next := C_POS_2_GRIP;
              END IF;
              
              -- นับเวลาต่อ (อีก 100 ticks = 1 วินาที)
              v_auto_move_timer := v_auto_move_timer - 1; 

            ELSIF (v_auto_move_timer = 0) THEN
              -- 2. เมื่อเวลาหมด (ครบ 3 วินาที)
              --    การขยับเสร็จแล้ว -> สั่ง "หนีบ"
              v_servo_pos_next(5) := C_GRIPPER_CLOSED;
              v_auto_move_timer := C_AUTO_MOVE_WAIT_SHORT; -- 0.5 วิ
              v_auto_move_state := STATE_2_WAIT_GRIP;
              
            ELSE
              -- 3. เวลาระหว่าง 300 -> 101 และ 99 -> 1
              --    (แขนกำลังเคลื่อนที่) ให้นับเวลาลงเฉยๆ
              v_auto_move_timer := v_auto_move_timer - 1;
            END IF;

            -- STATE 7: รอกริปเปอร์หนีบ (0.5 วินาที)
            WHEN STATE_2_WAIT_GRIP =>
              s_auto_move_state <= STATE_2_WAIT_GRIP;
              IF (v_auto_move_timer = 0) THEN    
                v_servo_pos_next := C_POS_RESET; -- สั่งทั้ง 6 servo
                v_auto_move_timer := C_AUTO_MOVE_WAIT_LONG; -- 2 วิ
                v_auto_move_state := STATE_2_WAIT_RESET;
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
					 IF (v_servo_pos_next(5) + 1000 > C_SERVO_DS3_MAX_PULSE) THEN
                    v_servo_pos_next(5) := C_SERVO_DS3_MAX_PULSE;
                  ELSE
                    v_servo_pos_next(5) := v_servo_pos_next(5) + 1000;
					END IF;
					 
              END IF;
              
            -- STATE 8: รอกลับถึง Reset (2 วินาที)
            WHEN STATE_2_WAIT_RESET =>
              s_auto_move_state <= STATE_2_WAIT_RESET;
              IF (v_auto_move_timer = 0) THEN
                -- เวลาหมด: สั่งปล่อยของ (เปิด Gripper)
                v_servo_pos_next(5) := C_GRIPPER_OPEN;
                v_auto_move_timer := C_AUTO_MOVE_WAIT_SHORT; -- 0.5 วิ
                v_auto_move_state := STATE_2_WAIT_RELEASE;
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
              END IF;

            -- STATE 9: รอกริปเปอร์ปล่อยของ (0.5 วินาที)
            WHEN STATE_2_WAIT_RELEASE =>
              s_auto_move_state <= STATE_2_WAIT_RELEASE;
              IF (v_auto_move_timer = 0) THEN
                -- เสร็จสิ้นภารกิจ!
                v_auto_move_state := STATE_IDLE;
                s_object_location <= 0; -- ล้าง Memory
              ELSE
                v_auto_move_timer := v_auto_move_timer - 1;
              END IF;

          END CASE;
          --====================================
          -- END OF STATE MACHINE
          --====================================

          -- Store computed next positions into buffer.
          s_servo_pos_buffer <= v_servo_pos_next;

        ELSE
          v_jog_counter := v_jog_counter + 1;
        END IF; -- End Jog Counter

        -- ----------------------------
        -- 4. PWM output compare (use stable s_servo_positions)
        -- ----------------------------
        FOR i IN 0 TO 5 LOOP
          IF (v_pwm_counter < s_servo_positions(i)) THEN
            pwm_servo_out(i) <= '1';
          ELSE
            pwm_servo_out(i) <= '0';
          END IF;
        END LOOP;

      END IF; -- reset_n

  END PROCESS SERVO_CONTROL_AND_PWM_PROCESS;
  
  --============================================================================
  -- Ultrasonic Data Latching (จับขอบขาขึ้น)
  --============================================================================
  -- 1. Synchronize data_valid signal
  SYNC_DATA_VALID_PROC : PROCESS(clk_main, reset_n)
  BEGIN
      IF (reset_n = '1') THEN
        s_data_valid_sync1 <= '0';
        s_data_valid_sync2 <= '0';
      ELSIF rising_edge(clk_main) THEN
        s_data_valid_sync1 <= ultrasonic_data_valid;
        s_data_valid_sync2 <= s_data_valid_sync1;
      END IF;
  END PROCESS;

  -- 2. Detect rising edge
  s_data_valid_rising <= (NOT s_data_valid_sync2) AND s_data_valid_sync1;
  
  -- 3. Synchronize data bus
  SYNC_DATA_BUS_PROC : PROCESS(clk_main, reset_n)
  BEGIN
    IF (reset_n = '1') THEN
        s_dist_in_sync <= (others => '0');
    ELSIF rising_edge(clk_main) THEN
        s_dist_in_sync <= ultrasonic_dist_in;
    END IF;
  END PROCESS;

  -- 4. Latch data on rising edge
  LATCH_DISTANCE_PROC : PROCESS(clk_main, reset_n)
  BEGIN
      IF (reset_n = '1') THEN
        s_latched_distance <= (others => '0');
      ELSIF rising_edge(clk_main) THEN
        IF (s_data_valid_rising = '1') THEN
          s_latched_distance <= s_dist_in_sync;
        END IF;
      END IF;
  END PROCESS;
  
  --============================================================================
  -- MODULE 2: BCD Converter
  --============================================================================
  U_BCD_Converter : BCD_converter
    PORT MAP (
      distance_input => s_latched_distance,
      hundreds       => s_bcd_hundreds,
      tens           => s_bcd_tens,
      unit           => s_bcd_unit
    );

  --============================================================================
  -- MODULE 3: Proximity Alert (Buzzer)
  --============================================================================
  PROXIMITY_ALERT_PROCESS : PROCESS(s_latched_distance)
    VARIABLE v_dist_int : INTEGER RANGE 0 TO 511;
  BEGIN
    v_dist_int := to_integer(unsigned(s_latched_distance));
    
    IF (v_dist_int > 0 AND v_dist_int < 15) THEN 
      s_prox_alert <= '1';
    ELSE
      s_prox_alert <= '0';
    END IF;
  END PROCESS;

  buzzer_out <= s_prox_alert;
  
  --============================================================================
  -- MODULE 4: UART Sender
  --============================================================================
  U_UART_SENDER : bcd_uart_sender
    PORT MAP (
      i_clk           => clk_main,
      i_reset_n       => reset_n,
      i_send_trigger  => s_uart_send_trigger,
      i_ultrasonic    => s_latched_distance,
      i_servo_0       => s_servo_0_8bit,
      i_servo_1       => s_servo_1_8bit,
      i_servo_2       => s_servo_2_8bit,
      i_servo_3       => s_servo_3_8bit,
      i_servo_4       => s_servo_4_8bit,
      i_servo_5       => s_servo_5_8bit,
      o_uart_tx_pin   => uart_tx_out,
		o_tx_busy       => s_uart_packet_busy
    );

  --============================================================================
  -- (ใหม่) Process สำหรับแปลง State เป็น 7-Segment (Common Anode)
  -- '0' = ON, '1' = OFF
  -- (g, f, e, d, c, b, a)
  --============================================================================
STATE_TO_7SEG_PROC : PROCESS(s_auto_move_state)
  BEGIN
    CASE s_auto_move_state IS
      WHEN STATE_IDLE => s_7seg_pattern <= "0111111";

      WHEN STATE_1_GOTO_POS1 | 
           STATE_1_WAIT_POS1 | 
           STATE_1_WAIT_POS2 | 
           STATE_1_WAIT_RESET =>
        s_7seg_pattern <= "0000110"; -- 1 

      WHEN STATE_2_CHECK | 
           STATE_2_WAIT_PICK | 
           STATE_2_WAIT_GRIP | 
           STATE_2_WAIT_RESET | 
           STATE_2_WAIT_RELEASE =>
        s_7seg_pattern <= "1101011"; -- 2 

      WHEN OTHERS => 
        s_7seg_pattern <= "1110111"; -- E (Error) 
        
    END CASE;
  END PROCESS STATE_TO_7SEG_PROC;
  
  leds_out <= s_latched_distance(7 DOWNTO 0);
  segment_out <= s_7seg_pattern;

END logic;