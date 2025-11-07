library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity BCD_converter is
    Port ( distance_input : in  STD_LOGIC_VECTOR (8 downto 0);
           hundreds : out  STD_LOGIC_VECTOR (3 downto 0);
           tens : out  STD_LOGIC_VECTOR (3 downto 0);
           unit : out  STD_LOGIC_VECTOR (3 downto 0));
end BCD_converter;

architecture Behavioral of BCD_converter is

begin
process(distance_input)
    variable i : integer := 0;
    variable bcd : std_logic_vector(20 downto 0);
begin

    bcd := (others => '0');
    bcd(8 downto 0) := distance_input;
    for i in 0 to 8 loop
        
        -- ต้องตรวจสอบและบวก 3 "ก่อน" shift
        if(i < 8) then
            if(unsigned(bcd(12 downto 9)) > 4) then
                bcd(12 downto 9) := std_logic_vector(unsigned(bcd(12 downto 9)) + 3);
            end if;
            if(unsigned(bcd(16 downto 13)) > 4) then
                bcd(16 downto 13) := std_logic_vector(unsigned(bcd(16 downto 13)) + 3);
            end if;
            if(unsigned(bcd(20 downto 17)) > 4) then
                bcd(20 downto 17) := std_logic_vector(unsigned(bcd(20 downto 17)) + 3);
            end if;
        end if;
        
        bcd(19 downto 0) := bcd(18 downto 0) & '0';
        -- Shift Left

    end loop;
    
    hundreds <= bcd(20 downto 17);
    tens <= bcd(16 downto 13);
    unit <= bcd(12 downto 9);

end process;
end Behavioral;