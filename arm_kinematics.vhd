library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity arm_kinematics is
    port (
        clk       : in  std_logic;
        reset     : in  std_logic;
        i_servo0  : in  std_logic_vector(7 downto 0); -- (a0) Not used in this 2D plane
        i_servo1  : in  std_logic_vector(7 downto 0); -- (a1)
        i_servo2  : in  std_logic_vector(7 downto 0); -- (a2)
        i_servo3  : in  std_logic_vector(7 downto 0); -- (a3)
        o_joint1_x : out std_logic_vector(9 downto 0);
        o_joint1_y : out std_logic_vector(9 downto 0);
        o_joint2_x : out std_logic_vector(9 downto 0);
        o_joint2_y : out std_logic_vector(9 downto 0);
        o_joint3_x : out std_logic_vector(9 downto 0);
        o_joint3_y : out std_logic_vector(9 downto 0)
    );
end arm_kinematics;

architecture behavioral of arm_kinematics is

    COMPONENT sincos_lut
        Port ( 
            clk        : in  STD_LOGIC;
            angle_in   : in  STD_LOGIC_VECTOR (7 downto 0);
            sin_out    : out STD_LOGIC_VECTOR (7 downto 0);
            cos_out    : out STD_LOGIC_VECTOR (7 downto 0)
        );
    END COMPONENT;

    -- Constants
    constant C_L1 : integer := 60;
    constant C_L2 : integer := 50;
    constant C_L3 : integer := 40;
    constant C_X0 : integer := 320; -- Base X-coordinate
    constant C_Y0 : integer := 240; -- Base Y-coordinate
    constant C_SCALE : integer := 127; -- Fixed-Point Scale (8-bit signed)
    
    -- Pipelining Signals
    -- Stage 0: Latch inputs
    signal r_a1 : unsigned(7 downto 0);
    signal r_a2 : unsigned(7 downto 0);
    signal r_a3 : unsigned(7 downto 0);
    -- Stage 1: LUT1 outputs and Sum 1
    signal r_a1_s : signed(7 downto 0);
    signal r_a1_c : signed(7 downto 0);
    signal r_a12  : unsigned(7 downto 0);
    -- Stage 2: LUT2 outputs and Sum 2
    signal r_a12_s : signed(7 downto 0);
    signal r_a12_c : signed(7 downto 0);
    signal r_a123 : unsigned(7 downto 0);
    -- Stage 3: LUT3 outputs
    signal r_a123_s : signed(7 downto 0);
    signal r_a123_c : signed(7 downto 0);
    -- Stage 4: Registered X/Y coordinates (Integers)
    signal r_j1_x, r_j1_y : integer;
    signal r_j2_x, r_j2_y : integer;
    signal r_j3_x, r_j3_y : integer;
    -- Wires for LUTs
    signal w_a1_s, w_a1_c   : std_logic_vector(7 downto 0);
    signal w_a12_s, w_a12_c  : std_logic_vector(7 downto 0);
    signal w_a123_s, w_a123_c : std_logic_vector(7 downto 0);
begin

    -- Instantiate LUTs
    LUT1_inst : sincos_lut
        port map (
            clk      => clk,
            angle_in => std_logic_vector(r_a1),
            sin_out  => w_a1_s,
            cos_out  => w_a1_c
        );
    LUT2_inst : sincos_lut
        port map (
            clk      => clk,
            angle_in => std_logic_vector(r_a12),
            sin_out  => w_a12_s,
            cos_out  => w_a12_c
        );
    LUT3_inst : sincos_lut
        port map (
            clk      => clk,
            angle_in => std_logic_vector(r_a123),
            sin_out  => w_a123_s,
            cos_out  => w_a123_c
        );
    
    -- Pipeline Process
    Pipeline_Proc : process(clk)
        variable v_j1_x_fx, v_j1_y_fx : signed(15 downto 0);
        variable v_j2_x_fx, v_j2_y_fx : signed(15 downto 0);
        variable v_j3_x_fx, v_j3_y_fx : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            if reset = '1' then
                -- Reset registers
                r_a1 <= (others => '0');
                r_a2 <= (others => '0');
                r_a3 <= (others => '0');
                r_a1_s <= (others => '0'); r_a1_c <= (others => '0');
                r_a12 <= (others => '0');
                r_a12_s <= (others => '0'); r_a12_c <= (others => '0');
                r_a123 <= (others => '0');
                r_a123_s <= (others => '0'); r_a123_c <= (others => '0');
                r_j1_x <= C_X0; r_j1_y <= C_Y0;
                r_j2_x <= C_X0; r_j2_y <= C_Y0;
                r_j3_x <= C_X0; r_j3_y <= C_Y0;
                
            else
                -- STAGE 0: Latch Inputs
                r_a1 <= unsigned(i_servo1);
                r_a2 <= unsigned(i_servo2);
                r_a3 <= unsigned(i_servo3);
                
                -- STAGE 1: Get LUT1, Calculate Sum 1
                r_a1_s <= signed(w_a1_s);
                r_a1_c <= signed(w_a1_c);
                r_a12  <= r_a1 + r_a2; -- (a1+a2)
                
                -- STAGE 2: Get LUT2, Calculate Sum 2, Calculate Joint 1
                r_a12_s <= signed(w_a12_s);
                r_a12_c <= signed(w_a12_c);
                r_a123  <= r_a12 + r_a3; -- (a1+a2+a3)
                
                -- Joint 1: (x0 + L1*cos(a1), y0 - L1*sin(a1))
                v_j1_x_fx := resize(to_signed(C_L1, 16) * r_a1_c, 16);
                v_j1_y_fx := resize(to_signed(C_L1, 16) * r_a1_s, 16);
                
                r_j1_x <= C_X0 + to_integer(v_j1_x_fx / C_SCALE);
                r_j1_y <= C_Y0 - to_integer(v_j1_y_fx / C_SCALE);
                
                -- STAGE 3: Get LUT3, Calculate Joint 2
                r_a123_s <= signed(w_a123_s);
                r_a123_c <= signed(w_a123_c);
                
                -- Joint 2: (x1 + L2*cos(a1+a2), y1 - L2*sin(a1+a2))
                v_j2_x_fx := resize(to_signed(C_L2, 16) * r_a12_c, 16);
                v_j2_y_fx := resize(to_signed(C_L2, 16) * r_a12_s, 16);
                
                r_j2_x <= r_j1_x + to_integer(v_j2_x_fx / C_SCALE);
                r_j2_y <= r_j1_y - to_integer(v_j2_y_fx / C_SCALE);
                
                -- STAGE 4: Calculate Joint 3
                -- Joint 3: (x2 + L3*cos(a1..3), y2 - L3*sin(a1..3))
                v_j3_x_fx := resize(to_signed(C_L3, 16) * r_a123_c, 16);
                v_j3_y_fx := resize(to_signed(C_L3, 16) * r_a123_s, 16);
                
                r_j3_x <= r_j2_x + to_integer(v_j3_x_fx / C_SCALE);
                r_j3_y <= r_j2_y - to_integer(v_j3_y_fx / C_SCALE);
                
            end if;
        end if;
    end process Pipeline_Proc;
    
    -- Output assignments
    o_joint1_x <= std_logic_vector(to_unsigned(r_j1_x, 10));
    o_joint1_y <= std_logic_vector(to_unsigned(r_j1_y, 10));
    o_joint2_x <= std_logic_vector(to_unsigned(r_j2_x, 10));
    o_joint2_y <= std_logic_vector(to_unsigned(r_j2_y, 10));
    o_joint3_x <= std_logic_vector(to_unsigned(r_j3_x, 10));
    o_joint3_y <= std_logic_vector(to_unsigned(r_j3_y, 10));

end behavioral;