--------------------------------------------------------------------------------
--
--  FileName:     debounce_digikey.vhd
--  Description:  Debounce logic circuit from Digikey forum
--                (https://forum.digikey.com/t/debounce-logic-circuit-vhdl/12573)
--  Modified by:  Gemini
--  Notes:        Set default CLK_FREQ to 20MHz and DEBOUNCE_TIME to 20ms
--                for this specific project.
--
--------------------------------------------------------------------------------
LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

ENTITY debounce IS
  GENERIC(
    CLK_FREQ      : INTEGER := 20_000_000; -- Set to 20 MHz per user spec
    DEBOUNCE_TIME : INTEGER := 10          -- Debounce time in milliseconds (20ms is safe)
  );
  PORT(
    clk        : IN  STD_LOGIC;                         --system clock
    reset_n    : IN  STD_LOGIC;                         --active low reset
    button_in  : IN  STD_LOGIC;                         --input from noisy button
    button_out : OUT STD_LOGIC                          --clean, debounced output
  );
END debounce;

ARCHITECTURE logic OF debounce IS
  -- Calculate how many clock cycles to wait for 20ms
  CONSTANT MAX_COUNT : INTEGER := (CLK_FREQ / 1000) * DEBOUNCE_TIME;
  
  -- Determine number of bits needed for the counter
  FUNCTION log2 (n : INTEGER) RETURN INTEGER IS
    VARIABLE m : INTEGER := n;
    VARIABLE l : INTEGER := 0;
  BEGIN
    WHILE (m > 0) LOOP
      m := m / 2;
      l := l + 1;
    END LOOP;
    RETURN l;
  END FUNCTION;

  CONSTANT COUNT_BITS : INTEGER := log2(MAX_COUNT);

  -- Internal signals
  SIGNAL count      : INTEGER RANGE 0 TO MAX_COUNT;
  SIGNAL button_reg : STD_LOGIC := '0';

BEGIN

  DEBOUNCE_PROC : PROCESS(clk, reset_n)
  BEGIN
    IF(reset_n = '1') THEN
      button_reg <= '0';
      count      <= 0;
    ELSIF(rising_edge(clk)) THEN
      IF(button_in = button_reg) THEN
        -- Button is stable (or has bounced back)
        count <= 0; -- Reset counter
      ELSE
        -- Button has changed, start counting
        IF(count = MAX_COUNT) THEN
          -- Timer has expired, signal is stable
          button_reg <= button_in; -- Accept the new value
          count      <= 0;         -- Reset counter
        ELSE
          -- Timer is still running
          count <= count + 1;
        END IF;
      END IF;
    END IF;
  END PROCESS;

  -- Assign the stable, registered value to the output
  button_out <= button_reg;

END logic;