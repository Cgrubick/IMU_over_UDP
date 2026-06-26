library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;   -- for stop (VHDL-2008)

-- =====================================================================
-- Top-level testbench for `top`.
--
-- Goal: drive the board-edge signals and emulate the ADXL362 over SPI so
-- the IMU FSM completes PBIT + config and starts streaming FIFO data.
-- That makes `data_valid` pulse, which exercises the converter ->
-- packet_tx path so you can watch whether packet_tx leaves IDLE_S.
--
-- The embedded ADXL362 model is behavioral (CPOL=CPHA=0):
--   * MOSI sampled on SCLK rising edge (MSB first)
--   * MISO presented on SCLK falling edge (MSB first)
--   * read-register (0x0B) of PARTID (0x02) returns 0xF2  -> PBIT passes
--   * read-FIFO  (0x0D) returns an incrementing test pattern 0x10,0x11,...
--   * writes (0x0A) are absorbed (MISO = 0)
-- =====================================================================

entity tb_top is
end entity tb_top;

architecture sim of tb_top is

    -- Board clock
    constant CLK_PERIOD : time := 10 ns;   -- 100 MHz

    -- DUT signals
    signal CLK100MHZ : std_logic := '0';
    signal RESET_N   : std_logic := '0';
    signal ETH_RXD   : std_logic_vector(1 downto 0) := "00";
    signal ETH_CRSDV : std_logic := '0';
    signal ETH_RXERR : std_logic := '0';
    signal LED       : std_logic_vector(15 downto 0);
    signal LED16_B, LED16_G, LED16_R : std_logic;
    signal LED17_B, LED17_G, LED17_R : std_logic;
    signal ACL_MISO  : std_logic := '0';
    signal ACL_MOSI  : std_logic;
    signal ACL_SCLK  : std_logic;
    signal ACL_CSN   : std_logic;
    signal ACL_INT   : std_logic_vector(1 downto 0) := "00";
    signal ETH_TXD   : std_logic_vector(1 downto 0);
    signal ETH_TXEN  : std_logic;
    signal ETH_REFCLK: std_logic;

begin

    -- ---------------------------------------------------------------
    -- DUT
    -- ---------------------------------------------------------------
    dut : entity work.top
        port map (
            CLK100MHZ  => CLK100MHZ,
            RESET_N    => RESET_N,
            ETH_RXD    => ETH_RXD,
            ETH_CRSDV  => ETH_CRSDV,
            ETH_RXERR  => ETH_RXERR,
            LED        => LED,
            LED16_B    => LED16_B,
            LED16_G    => LED16_G,
            LED16_R    => LED16_R,
            LED17_B    => LED17_B,
            LED17_G    => LED17_G,
            LED17_R    => LED17_R,
            ACL_MISO   => ACL_MISO,
            ACL_MOSI   => ACL_MOSI,
            ACL_SCLK   => ACL_SCLK,
            ACL_CSN    => ACL_CSN,
            ACL_INT    => ACL_INT,
            ETH_TXD    => ETH_TXD,
            ETH_TXEN   => ETH_TXEN,
            ETH_REFCLK => ETH_REFCLK
        );

    -- ---------------------------------------------------------------
    -- 100 MHz clock
    -- ---------------------------------------------------------------
    clk_gen : process
    begin
        CLK100MHZ <= '0';
        wait for CLK_PERIOD / 2;
        CLK100MHZ <= '1';
        wait for CLK_PERIOD / 2;
    end process;

    -- ---------------------------------------------------------------
    -- Reset + stimulus
    -- ---------------------------------------------------------------
    stim : process
    begin
        RESET_N <= '0';
        ACL_INT <= "00";
        wait for 500 ns;
        RESET_N <= '1';

        -- Wait for the MMCM to lock and the IMU PBIT + config to run,
        -- then hold the FIFO-watermark interrupt high so the FSM keeps
        -- issuing FIFO reads (continuous streaming -- a sim simplification).
        wait for 150 us;
        ACL_INT(0) <= '1';

        -- Run long enough to see several packets attempt to go out.
        wait for 400 us;
        report "tb_top: simulation time limit reached" severity note;
        stop;
    end process;

    -- ---------------------------------------------------------------
    -- Behavioral ADXL362 SPI slave model (CPOL = CPHA = 0)
    -- ---------------------------------------------------------------
    adxl362_model : process(ACL_CSN, ACL_SCLK)
        variable bitn   : integer range 0 to 7 := 7;  -- bit being shifted (MSB first)
        variable byten  : integer := 0;               -- byte index within the transaction
        variable mosi_b : std_logic_vector(7 downto 0) := (others => '0');
        variable cmd_v  : std_logic_vector(7 downto 0) := (others => '0');
        variable addr_v : std_logic_vector(7 downto 0) := (others => '0');
        variable resp_v : std_logic_vector(7 downto 0) := (others => '0');
    begin
        if ACL_CSN = '1' then
            -- Deselected: reset the transaction
            bitn   := 7;
            byten  := 0;
            cmd_v  := (others => '0');
            addr_v := (others => '0');
            ACL_MISO <= '0';

        elsif falling_edge(ACL_SCLK) then
            -- Present the MISO bit the master will sample on the next rising edge
            resp_v := (others => '0');
            if cmd_v = x"0B" and byten >= 2 then          -- read register
                if addr_v = x"02" then                    -- PARTID
                    resp_v := x"F2";
                else
                    resp_v := x"00";
                end if;
            elsif cmd_v = x"0D" and byten >= 1 then        -- read FIFO
                resp_v := std_logic_vector(to_unsigned(16 + (byten - 1), 8)); -- 0x10,0x11,...
            end if;
            ACL_MISO <= resp_v(bitn);

        elsif rising_edge(ACL_SCLK) then
            -- Master samples MISO here; we sample MOSI here (MSB first)
            mosi_b := mosi_b(6 downto 0) & ACL_MOSI;
            if bitn = 0 then
                if    byten = 0 then cmd_v  := mosi_b;
                elsif byten = 1 then addr_v := mosi_b;
                end if;
                bitn  := 7;
                byten := byten + 1;
            else
                bitn := bitn - 1;
            end if;
        end if;
    end process;

end architecture sim;
