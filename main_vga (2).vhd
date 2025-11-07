library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

library UNISIM;
use UNISIM.VComponents.all;

entity top_vga is
    port (
        clk20_in      : in  std_logic;              -- 20 MHz external clock input
        pb1_in        : in  std_logic;              -- Reset (active high)
        
        -- VGA Output
        red           : out std_logic;
        green         : out std_logic;
        blue          : out std_logic;
        hs_out        : out std_logic;
        vs_out        : out std_logic;
    
        -- Arm/Ultrasonic Input (UART RX)
        uart_rx_pin   : in  std_logic
        
    
    );
end top_vga;

architecture Behavioral of top_vga is

    -- === Clock and Reset Signals ===
    signal clk25     : std_logic;
    signal clk20_dcm : std_logic;
    signal locked    : std_logic;
    signal reset_vga : std_logic;
    signal r_debug_led : std_logic := '0';

    -- === UART Communication Signals ===
    signal uart_data_out   : std_logic_vector(7 downto 0);
    signal uart_data_valid : std_logic;
    
    -- RX FSM states (9-Byte packet: H, U_H, U_L, S0-S5)
    type T_RX_STATE is (
        HUNT_HEADER,
        GET_ULTRA_H, 
        GET_ULTRA_L, 
        GET_S0,      
        GET_S1,      
        GET_S2,      
        GET_S3,      
        GET_S4,      
        GET_S5,      
        COMMIT       
    );
    signal rx_state : T_RX_STATE := HUNT_HEADER;

    -- === Data Latches (T: Temporary, S: Synchronous) ===
    
    -- Temporary Registers (t_ signals)
    signal t_ultra_h : std_logic := '0';
    signal t_ultra_l : std_logic_vector(7 downto 0) := (others => '0');
    signal t_servo0_x, t_servo1_y, t_servo2_z, t_servo3_w, t_servo4_a, t_servo5_b : std_logic_vector(7 downto 0) := (others => '0');
    -- Synchronous Registers (s_ signals)
    signal s_ultra_dist : std_logic_vector(8 downto 0) := (others => '0');
    signal s_servo0_x, s_servo1_y, s_servo2_z : std_logic_vector(7 downto 0) := (others => '0');
    signal s_servo3_w : std_logic_vector(7 downto 0) := (others => '0');
    signal s_servo4_a, s_servo5_b : std_logic_vector(7 downto 0) := (others => '0');
    signal s_detected : std_logic := '0';

    -- REMOVED: BCD signals for Servos s0_bcd_h, s0_bcd_t, s0_bcd_u, etc.
    
    -- NEW: Raw 8-bit servo values for direct display on VGA
    signal s_servo0_display, s_servo1_display, s_servo2_display, 
           s_servo3_display, s_servo4_display, s_servo5_display : std_logic_vector(7 downto 0);
    
    -- Arm Kinematics outputs (10-bit coordinates)
    signal s_j1_x, s_j1_y : std_logic_vector(9 downto 0);
    signal s_j2_x, s_j2_y : std_logic_vector(9 downto 0);
    signal s_j3_x, s_j3_y : std_logic_vector(9 downto 0);
    
    -- === CDC Registers (Stage 1 & 2 - clk25 domain) ===
    signal r1_ultra_dist, r2_ultra_dist : std_logic_vector(8 downto 0);
    -- REMOVED: r1/r2_sX_bcd_... signals
    
    -- NEW: CDC for raw 8-bit servo values
    signal r1_servo0_display, r2_servo0_display : std_logic_vector(7 downto 0);
    signal r1_servo1_display, r2_servo1_display : std_logic_vector(7 downto 0);
    signal r1_servo2_display, r2_servo2_display : std_logic_vector(7 downto 0);
    signal r1_servo3_display, r2_servo3_display : std_logic_vector(7 downto 0);
    signal r1_servo4_display, r2_servo4_display : std_logic_vector(7 downto 0);
    signal r1_servo5_display, r2_servo5_display : std_logic_vector(7 downto 0);

    signal r1_servo0_x, r1_servo1_y, r1_servo2_z, r2_servo0_x, r2_servo1_y, r2_servo2_z : std_logic_vector(7 downto 0);
    signal r1_servo3_w, r2_servo3_w : std_logic_vector(7 downto 0);
    signal r1_servo4_a, r2_servo4_a : std_logic_vector(7 downto 0);
    signal r1_servo5_b, r2_servo5_b : std_logic_vector(7 downto 0);
    signal r1_detected, r2_detected : std_logic;
    signal clk20 : std_logic;

   

    -- === Component Declarations ===
    
    COMPONENT clk25_gen
        PORT ( CLK_IN1:in std_logic; CLK_OUT1:out std_logic; CLK_OUT_20MHZ:out std_logic; LOCKED:out std_logic; RESET:in std_logic );
    END COMPONENT;

    COMPONENT uart_rx
        Port ( clk:in STD_LOGIC; rx_pin:in STD_LOGIC; data_out:out STD_LOGIC_VECTOR (7 downto 0); data_valid:out STD_LOGIC );
    END COMPONENT;

    -- BCD_converter is not used
    COMPONENT BCD_converter
        PORT( distance_input:IN std_logic_vector(8 downto 0); hundreds:OUT std_logic_vector(3 downto 0); tens:OUT std_logic_vector(3 downto 0); unit:OUT std_logic_vector(3 downto 0) );
    END COMPONENT;

    COMPONENT arm_kinematics
        Port ( clk, reset:in STD_LOGIC; i_servo0, i_servo1, i_servo2, i_servo3:in STD_LOGIC_VECTOR (7 downto 0); o_joint1_x, o_joint1_y, o_joint2_x, o_joint2_y, o_joint3_x, o_joint3_y:out STD_LOGIC_VECTOR (9 downto 0) );
    END COMPONENT;

    COMPONENT VGA
        port ( clk20_in, locked_in, reset_in, detected_in:in std_logic; 
            
            -- ❌ แก้ไข: ลบ bcd_meters, bcd_deci, bcd_centi
            -- ✅ เพิ่ม: i_ultrasonic_raw
            i_ultrasonic_raw : in STD_LOGIC_VECTOR(8 downto 0); -- ใช้ 9-bit เพื่อให้ตรงกับ s_ultra_dist
            
            -- NEW: Raw 8-bit servo inputs for display
            i_servo0_bin, i_servo1_bin, i_servo2_bin, i_servo3_bin, 
            i_servo4_bin, i_servo5_bin : in STD_LOGIC_VECTOR(7 downto 0);
            
            i_j1_x, i_j1_y, i_j2_x, i_j2_y, i_j3_x, i_j3_y:in STD_LOGIC_VECTOR(9 downto 0);
         
            red, green, blue, hs_out, vs_out:out std_logic
             );
    END COMPONENT;

begin
    clk20 <= clk20_in;
    reset_vga <= pb1_in;
    
    -- === Component Instantiations (Clock/UART) ===
    clk_gen_inst : entity work.clk25_gen
        port map ( CLK_IN1 => clk20, CLK_OUT1 => clk25, CLK_OUT_20MHZ => clk20_dcm, LOCKED => locked, RESET => '0' );
    UART_RX_INST : entity work.uart_rx
        port map ( clk => clk20_dcm, rx_pin => uart_rx_pin, data_out => uart_data_out, data_valid => uart_data_valid,reset_in => reset_vga );

    -- === BCD Conversion for Ultrasonic (and Found Detector Logic) ===
    
    process(s_ultra_dist) -- Servos are not part of this BCD conversion anymore
        variable ultra_int : integer;
    begin
        -- 1. Ultrasonic Distance (9 bits -> BCD & Found Detector)
        ultra_int := to_integer(unsigned(s_ultra_dist));
        
        -- Found Detector Logic (Found เมื่อ 1 < Distance < 15)
        if (ultra_int > 0 and ultra_int < 10) then
            s_detected <= '1';
        else
            s_detected <= '0';
        end if;
        
        
    end process;
    
    ---
    -- === UART Receive Finite State Machine (RX FSM) ===
    process(clk20_dcm, reset_vga)
    begin
        if reset_vga = '1' then
            rx_state <= HUNT_HEADER;
        elsif rising_edge(clk20_dcm) then
            if uart_data_valid = '1' then
                r_debug_led <= not r_debug_led;
                case rx_state is
                    when HUNT_HEADER =>
                        if uart_data_out = X"AA" then rx_state <= GET_ULTRA_H;
                        else rx_state <= HUNT_HEADER; end if;
                        
                    when GET_ULTRA_H => 
                        t_ultra_h <= uart_data_out(0);
                        rx_state <= GET_ULTRA_L;
                    when GET_ULTRA_L => 
                        t_ultra_l <= uart_data_out;
                        rx_state <= GET_S0;
                    when GET_S0 => t_servo0_x <= uart_data_out; rx_state <= GET_S1;
                    when GET_S1 => t_servo1_y <= uart_data_out; rx_state <= GET_S2;
                    when GET_S2 => t_servo2_z <= uart_data_out; rx_state <= GET_S3;
                    when GET_S3 => t_servo3_w <= uart_data_out; rx_state <= GET_S4;
                    when GET_S4 => t_servo4_a <= uart_data_out; rx_state <= GET_S5;
                    when GET_S5 => t_servo5_b <= uart_data_out; rx_state <= COMMIT;
                    when COMMIT =>
                        -- 1. ✅ FIX: Commit Ultra (8-bit) -> s_ultra_dist (9-bit)
                        --    (Ultra Data มาจาก t_servo3_w)
                        s_ultra_dist <= '0' & t_servo3_w; 

                        -- 2. ✅ FIX: Commit Servo 3 (8-bit) -> s_servo3_w
                        --    (Servo 3 Data มาจาก t_ultra_l)
                        s_servo3_w   <= t_ultra_l; 

                        -- 3. ✅ FIX: Servo 0, 1, 2, 4, 5 (Commit ข้อมูลของตัวเอง)
                        --    (ถ้าค่าเหล่านี้ไม่เปลี่ยน แสดงว่าข้อมูลที่ส่งมาไม่เปลี่ยน)
                        s_servo0_x   <= t_servo0_x;
                        s_servo1_y   <= t_servo1_y;
                        s_servo2_z   <= t_servo2_z;
                        s_servo4_a   <= t_servo4_a;
                        s_servo5_b   <= t_servo5_b;
                        
                        -- ❌ ละทิ้ง t_ultra_h (บิตสูงของ Ultra/Servo3)

                        rx_state     <= HUNT_HEADER;
                end case;
            end if;
        end if;
    end process;
    ---

        ---
---
    -- === Clock Domain Crossing (CDC) Synchronizer ===
    CDC_Sync_Process: process(clk25)
    begin
        if rising_edge(clk25) then
            -- Stage 1: Capture data from s_ signals (input domain)
            r1_ultra_dist <= s_ultra_dist;
            r1_detected   <= s_detected;

            -- CDC for raw 8-bit servo values (Display)
            r1_servo0_display <= s_servo0_x;
            r1_servo1_display <= s_servo1_y;
            r1_servo2_display <= s_servo2_z;
            r1_servo3_display <= s_servo3_w;
            r1_servo4_display <= s_servo4_a;
            r1_servo5_display <= s_servo5_b;
            
            -- CDC for raw 8-bit servo values (Kinematics)
            r1_servo0_x <= s_servo0_x;
            r1_servo1_y <= s_servo1_y;
            r1_servo2_z <= s_servo2_z;
            r1_servo3_w <= s_servo3_w;
            r1_servo4_a <= s_servo4_a;
            r1_servo5_b <= s_servo5_b;
            
            -- Stage 2: Release safely synchronized data (r2_ signals)
            r2_ultra_dist <= r1_ultra_dist;
            r2_detected   <= r1_detected;
            
            -- ✅✅✅
            -- ✅ ตรวจสอบการคัดลอกและวางในส่วนนี้ให้ถูกต้อง (1-to-1)
            -- ✅✅✅
            
            -- Release CDC for raw 8-bit servo values (Display)
            r2_servo0_display <= r1_servo0_display; -- S0 <= S0
            r2_servo1_display <= r1_servo1_display; -- S1 <= S1
            r2_servo2_display <= r1_servo2_display; -- S2 <= S2
            r2_servo3_display <= r1_servo3_display; -- S3 <= S3
            r2_servo4_display <= r1_servo4_display; -- S4 <= S4
            r2_servo5_display <= r1_servo5_display; -- S5 <= S5

            -- Release CDC for raw 8-bit servo values (Kinematics)
            r2_servo0_x <= r1_servo0_x; -- S0 <= S0
            r2_servo1_y <= r1_servo1_y; -- S1 <= S1
            r2_servo2_z <= r1_servo2_z; -- S2 <= S2
            r2_servo3_w <= r1_servo3_w; -- S3 <= S3
            r2_servo4_a <= r1_servo4_a; -- S4 <= S4
            r2_servo5_b <= r1_servo5_b; -- S5 <= S5
        end if;
    end process CDC_Sync_Process;


    ---
    -- === Component Instantiations (ARM, VGA) ===
    
    ARM_KINEMATICS_INST : entity work.arm_kinematics
        port map (
            clk => clk25, reset => reset_vga,
            i_servo0 => r2_servo0_x, i_servo1 => r2_servo1_y, i_servo2 => r2_servo2_z,
            i_servo3 => r2_servo3_w,
            o_joint1_x => s_j1_x, o_joint1_y => s_j1_y,
            o_joint2_x => s_j2_x, o_joint2_y => s_j2_y,
            o_joint3_x => s_j3_x, o_joint3_y => s_j3_y
        );
    vga_inst : entity work.VGA
        port map (
            clk20_in => clk25, locked_in => locked, reset_in => reset_vga,
            detected_in => r2_detected,
            i_ultrasonic_raw => r2_ultra_dist,
            
            -- ✅ NEW: Raw 8-bit servo inputs
            i_servo0_bin => r2_servo0_display, 
            i_servo1_bin => r2_servo1_display, 
            i_servo2_bin => r2_servo2_display, 
            i_servo3_bin => r2_servo3_display, 
            i_servo4_bin => r2_servo4_display, 
            i_servo5_bin => r2_servo5_display,
            
            -- ✅ NEW: Arm Kinematics (Joint Coordinates 10-bit)
            i_j1_x => s_j1_x, 
            i_j1_y => s_j1_y,
            i_j2_x => s_j2_x, 
            i_j2_y => s_j2_y, 
            i_j3_x => s_j3_x, 
            i_j3_y => s_j3_y,
            
            -- VGA Output
            red      => red, 
            green    => green, 
            blue     => blue,
            hs_out   => hs_out, 
            vs_out   => vs_out
        );


end Behavioral;