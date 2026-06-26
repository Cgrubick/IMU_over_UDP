library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity imu_to_axi_s_conv is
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
end entity imu_to_axi_s_conv;

architecture rtl of imu_to_axi_s_conv is

    -- 8 real data bytes (x,y,z,temp), zero-padded up to the packet_tx payload size
    constant PAYLOAD_BYTES : natural := 64;   -- must match packet_tx PAYLOAD_BYTE_COUNT
    constant DATA_BYTES    : natural := 8;    -- x,y,z,temp = 4 words

    signal tvalid_r   : std_logic := '0';
    signal tlast_r    : std_logic := '0';
    signal busy       : std_logic := '0';            -- streaming a payload out
    signal byte_count : unsigned(5 downto 0) := (others => '0'); -- selects 0..63

    -- Latched sample words (captured when data_valid pulses)
    signal x_l        : std_logic_vector(15 downto 0) := (others => '0');
    signal y_l        : std_logic_vector(15 downto 0) := (others => '0');
    signal z_l        : std_logic_vector(15 downto 0) := (others => '0');
    signal t_l        : std_logic_vector(15 downto 0) := (others => '0');

begin

    process(clk, rst_n)
    begin
        if rst_n = '0' then
            tvalid_r   <= '0';
            tlast_r    <= '0';
            busy       <= '0';
            byte_count <= (others => '0');
            x_l        <= (others => '0');
            y_l        <= (others => '0');
            z_l        <= (others => '0');
            t_l        <= (others => '0');
        elsif rising_edge(clk) then
            if busy = '0' then
                -- Idle: capture a whole sample when one is ready
                if data_valid = '1' then
                    x_l        <= x_vel;
                    y_l        <= y_vel;
                    z_l        <= z_vel;
                    t_l        <= temp;
                    byte_count <= (others => '0');
                    tvalid_r   <= '1';
                    tlast_r    <= '0';
                    busy       <= '1';
                end if;
            else
                -- Streaming: advance only on an accepted beat
                if M_AXI_S_TREADY = '1' then
                    if byte_count = PAYLOAD_BYTES - 1 then
                        -- final byte accepted -> done
                        tvalid_r <= '0';
                        tlast_r  <= '0';
                        busy     <= '0';
                    else
                        byte_count <= byte_count + 1;
                        if byte_count = PAYLOAD_BYTES - 2 then
                            tlast_r <= '1';   -- assert with the last byte
                        end if;
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- Byte select: first 8 bytes carry the sample (low byte of each word first,
    -- matching the ADXL362 read order); bytes 8..63 are zero padding.
    process(byte_count, x_l, y_l, z_l, t_l)
    begin
        case to_integer(byte_count) is
            when 0 => M_AXI_S_TDATA <= x_l(7  downto 0);
            when 1 => M_AXI_S_TDATA <= x_l(15 downto 8);
            when 2 => M_AXI_S_TDATA <= y_l(7  downto 0);
            when 3 => M_AXI_S_TDATA <= y_l(15 downto 8);
            when 4 => M_AXI_S_TDATA <= z_l(7  downto 0);
            when 5 => M_AXI_S_TDATA <= z_l(15 downto 8);
            when 6 => M_AXI_S_TDATA <= t_l(7  downto 0);
            when 7 => M_AXI_S_TDATA <= t_l(15 downto 8);
            when others => M_AXI_S_TDATA <= (others => '0');  -- padding
        end case;
    end process;

    M_AXI_S_TVALID <= tvalid_r;
    M_AXI_S_TLAST  <= tlast_r;

end architecture;