
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use ieee.NUMERIC_STD.all;

entity top is
    port (
        CLK100MHZ   : in std_logic;
        RESET_N     : in std_logic;
        ETH_RXD     : in std_logic_vector(1 downto 0);
        ETH_CRSDV   : in std_logic;    
        ETH_RXERR   : in std_logic;
        LED         : out std_logic_vector(15 downto 0);
        LED16_B     : out std_logic;
        LED16_G     : out std_logic;
        LED16_R     : out std_logic;
        LED17_B     : out std_logic;
        LED17_G     : out std_logic;
        LED17_R     : out std_logic;
        -- Accelerometer 
        ACL_MISO    : in std_logic;
        ACL_MOSI    : out std_logic;
        ACL_SCLK    : out std_logic;
        ACL_CSN     : out std_logic;
        ACL_INT     : in std_logic_vector(1 downto 0);
        ETH_TXD     : out std_logic_vector(1 downto 0);
        ETH_TXEN    : out std_logic;
        ETH_REFCLK  : out std_logic;

        -- IMU Debug Stubs
        ACL_MISO_stub : out std_logic;
        ACL_MOSI_stub : out std_logic;
        ACL_SCLK_stub : out std_logic;
        ACL_CSN_stub  : out std_logic;
        ACL_INT_0_stub: out std_logic
    );
end entity top;

architecture rtl of top is

    component adxl362_ctrl is
        port (
            clk         : in std_logic;
            rst_n       : in std_logic;
            command     : in std_logic_vector(7 downto 0); -- 00 - Idle, 0A - Write Reg, 0B - Read Reg,  0D - Read FIFO
            imu_reg     : in std_logic_vector(7 downto 0);
            ACL_INT     : in std_logic_vector(1 downto 0);
            ACL_MISO    : in std_logic;
            ACL_MOSI    : out std_logic;
            ACL_SCLK    : out std_logic; -- idles at a low level for CPHA = CPOL = 0
            ACL_CSN     : out std_logic;
            x_vel       : out std_logic_vector(15 downto 0);
            y_vel       : out std_logic_vector(15 downto 0);
            z_vel       : out std_logic_vector(15 downto 0);
            temp        : out std_logic_vector(15 downto 0);
            data_valid  : out std_logic;
            pbit_fail   : out std_logic;
            pbit_done   : out std_logic
        );
    end component;

    component clk_wiz_0
        port (
            MCLK        : out    std_logic;
            ETHCLK      : out    std_logic;
            resetn      : in     std_logic;
            clk_in1     : in     std_logic
        );
    end component;
        
    component packet_tx is
        port (
            clk             : in std_logic;
            reset_n         : in std_logic;
            S_AXI_S_TVALID  : in std_logic;
            S_AXI_S_TDATA   : in std_logic_vector(7 downto 0);
            S_AXI_S_TLAST   : in std_logic;
            S_AXI_S_TREADY  : out std_logic;
            ETH_TXD         : out std_logic_vector(1 downto 0);
            ETH_TXEN        : out std_logic
        );
    end component;

    component imu_to_axi_s_conv is
        port (
            clk             : in std_logic;
            rst_n           : in std_logic;
            x_vel           : in std_logic_vector(15 downto 0);
            y_vel           : in std_logic_vector(15 downto 0);
            z_vel           : in std_logic_vector(15 downto 0);
            temp            : in std_logic_vector(15 downto 0);
            data_valid      : in std_logic;
	    	M_AXI_S_TREADY  : in std_logic;
            M_AXI_S_TVALID  : out std_logic;
	    	M_AXI_S_TDATA   : out std_logic_vector(7 downto 0);
	    	M_AXI_S_TLAST   : out std_logic      
        );
    end component;

    signal error                : std_logic := '0';
    signal eth_clk              : std_logic; --  50 MHz RMII reference clock
    signal m_clk                : std_logic;
    signal s_clk                : std_logic;
    signal m_clk_cnt            : unsigned(2 downto 0);

    signal right_left_sel       : std_logic;
    signal s_clk_cnt            : unsigned(7 downto 0);

    signal watchdog             : unsigned(11 downto 0); 
    signal prev_right_left_sel  : std_logic;

    signal M_AXI_S_TVALID       : std_logic;
    signal M_AXI_S_TDATA        : std_logic_vector(7 downto 0);
    signal M_AXI_S_TLAST        : std_logic;
    signal M_AXI_S_TREADY       : std_logic;

    -- IMU Signals
    signal command              : std_logic_vector(7 downto 0) := x"00";
    signal imu_reg              : std_logic_vector(7 downto 0) := x"00";
    signal x_vel                : std_logic_vector(15 downto 0);
    signal y_vel                : std_logic_vector(15 downto 0);
    signal z_vel                : std_logic_vector(15 downto 0);
    signal temp                 : std_logic_vector(15 downto 0);
    signal data_valid           : std_logic;
    signal pbit_fail            : std_logic;
    signal pbit_done            : std_logic;

begin

    mclk : clk_wiz_0
       port map (
       MCLK     => m_clk,      -- ~22 MHz
       ETHCLK   => eth_clk,    --  50 MHz
       resetn   => RESET_N,
       clk_in1  => CLK100MHZ
    );

    imu :  adxl362_ctrl
     port map(
        clk         => eth_clk,
        rst_n       => RESET_N,
        command     => command,
        imu_reg     => imu_reg,
        ACL_INT     => ACL_INT,
        ACL_MISO    => ACL_MISO,
        ACL_MOSI    => ACL_MOSI,
        ACL_SCLK    => ACL_SCLK,
        ACL_CSN     => ACL_CSN,
        x_vel       => x_vel,
        y_vel       => y_vel,
        z_vel       => z_vel,
        temp        => temp,
        data_valid  => data_valid,
        pbit_fail   => pbit_fail,
        pbit_done   => pbit_done
    );

    tx : packet_tx
       port map (
       clk            => eth_clk,
       reset_n        => RESET_N,
       S_AXI_S_TVALID => M_AXI_S_TVALID,
       S_AXI_S_TDATA  => M_AXI_S_TDATA,
       S_AXI_S_TLAST  => M_AXI_S_TLAST,
       S_AXI_S_TREADY => M_AXI_S_TREADY,
       ETH_TXD        => ETH_TXD,
       ETH_TXEN       => ETH_TXEN
    );

    imu_to_axis : imu_to_axi_s_conv
     port map(
        clk             => eth_clk,
        rst_n           => RESET_N,
        x_vel           => x_vel,
        y_vel           => y_vel,
        z_vel           => z_vel,
        temp            => temp,
        data_valid      => data_valid,
        M_AXI_S_TREADY  => M_AXI_S_TREADY,
        M_AXI_S_TVALID  => M_AXI_S_TVALID,
        M_AXI_S_TDATA   => M_AXI_S_TDATA,
        M_AXI_S_TLAST   => M_AXI_S_TLAST
    );


    ETH_REFCLK <= eth_clk;

    -- ERROR REPORTING RGB LEDS
    -- IMU PBIT, BLUE - pbit in progress, RED - pbit failed, GREEN - PBIT success 
    LED16_G <= '1' when pbit_done = '1' and pbit_fail = '0' else '0';
    LED16_R <= '1' when pbit_done = '1' and pbit_fail = '1' else '0';
    LED16_B <= '1' when pbit_done = '0' else '0';

    LED17_G <= not ETH_RXERR;
    LED17_R <= ETH_RXERR;
    LED17_B <= '0';

    -- debugging SPI on IMU to see it from scope
    ACL_MISO_stub  <= ACL_MISO;
    ACL_MOSI_stub  <= ACL_MOSI;
    ACL_SCLK_stub  <= ACL_SCLK;
    ACL_CSN_stub   <= ACL_CSN;
    ACL_INT_0_stub <= ACL_INT(0);
    

end architecture;