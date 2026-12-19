-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Binnacle
-- Author:              czartroniks
--
-- The scope screens of imagined starships, Helm's sibling: a whole-screen
-- instrument wall drawn fresh every field. A layout engine cuts the screen into
-- panels; the squarish ones become round scopes (radar sweeps with a fading
-- trail and camera blips, ring gauges, dials with ticks, dots and dashes, a clock
-- face with hour, minute and second hands, pie charts, crosshairs), the long
-- ones graph traces, the thin ones bar meters and light grids. Sixteen styles
-- change what everything is made of (frames, line or solid, round or square,
-- which instruments, which scope faces and rings, which colours); 64 layouts
-- per style. Every round shape and frame corner has a smooth (antialiased)
-- edge. The camera drives the instruments: radar blips light where the picture
-- is bright under the scope, traces follow the picture along their line, meters
-- and lights read it at their own place. P12 pushes every value together; past
-- 80 % (display) the room goes to red alert. Mirror folds the left half of the
-- layout onto the right. No text (Helm has the words, labels and readouts).
--
-- Engine:
--   layout   every vertical blanking a guillotine splitter (hash-driven, a stack
--            in block RAM) cuts a 30 x 16 grid of 64-unit cells (22 x 16 at SD)
--            into at most 32 panels (under Mirror the left half, folded); each
--            gets a kind from the style's kind table (a scope wants a squarish
--            panel two cells or more each way), pitches, a variant, a colour,
--            a seed. Records go to a table, panel numbers to a cell map.
--   pixel    cell map -> record -> panel-local coordinates (virtual 1080-line
--            units) -> frame (elbow bars, box, brackets, bezel, header, chamfer,
--            hazard) -> element cell (power-of-two pitches, centred) -> one hash
--            per element -> its value: two triangle LFOs, mixed toward the
--            camera at the element's centre by Camera, plus P12's offset.
--   CORDIC   the corner (or scope-centre) offsets, folded into the first
--            octant, through eight vectoring rotations (each one adder of a
--            conditionally inverted operand): the radius in eighths of a unit
--            (gain 1 - 1/8 - 1/64) and the angle in 1/1024 turn, the angle from
--            a 256-entry table of the eight decisions.
--   edges    the radius' signed distance to the outer and the inner edge gives
--            a coverage ramp one pixel wide (in eighths) at 1080 lines and
--            about one at 720 and SD, for rounded bodies, pills, circles, scope
--            rims and frame corners; square shapes stay crisp.
--   scopes   from radius and angle: the hands against the running clock, the
--            sweep and its trail against a phase, the pie against its share,
--            ring bands (8 .. 128 units by the scope's size) drawn as thin rings,
--            double rings, ticks, dots or dashes by the style's ring row, blips
--            as discs in the camera's 32-unit cells. Traces: two waves running
--            along the line with the camera's column, a stroke between this
--            column's level and the last, over a 32-unit grid.
--   camera   luma averaged into 32 x 32-unit cells (two sample lines a cell
--            row, a one-pole filter along the line), written in horizontal
--            blanking (no read collision with the display).
--   output   two reads of the palette table (16 palettes x 4 levels x 8
--            colours; U/V swapped at the output for the hardware): the colour
--            in front of an edge and the one behind it, luma blended by the
--            coverage, chroma from the larger share; scanlines by level,
--            [1 2 2 2 1] / 8 chroma smoothing (HD HDMI bars), blanked outside a
--            generated parity-locked avid. Wide element state crosses the
--            CORDIC stages in a block-RAM delay ring.
--
-- Latency: 40 clocks in every mode. processing_delay_clks = 40.
--
-- Register map:
--   registers_in(0)    K1 Style    16 styles
--   registers_in(1)    K2 Layout   64 layouts per style
--   registers_in(2)    K3 Density  few big panels .. many small ones
--   registers_in(3)    K4 Colour   1 = the style's own palette, then the other 15
--   registers_in(4)    K5 Motion   animation speed (sweeps, traces, blink, LFOs)
--   registers_in(5)    K6 Camera   camera (or Osc) strength on every value
--   registers_in(6)(0) S7  Scopes  native / swapped (sweep and pie <-> hands and crosshair)
--   registers_in(6)(1) S8  Fill    native / inverse (solid <-> outline)
--   registers_in(6)(2) S9  Gauges  native / swapped (ring bands, trace and meter looks)
--   registers_in(6)(3) S10 Mirror  off / on (the left half folded onto the right)
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Level   every control value at once; top = red alert
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture binnacle of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 40;

    -- panel kinds
    constant K_POL : unsigned(2 downto 0) := "000";   -- a scope (radar, rings, dial, clock, pie)
    constant K_MTR : unsigned(2 downto 0) := "001";   -- meters: a bar graph
    constant K_LIT : unsigned(2 downto 0) := "010";
    constant K_TRC : unsigned(2 downto 0) := "101";   -- a graph trace

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    function f_tri(p : unsigned(8 downto 0)) return unsigned is
    begin
        if p(8) = '1' then
            return not p(7 downto 0);
        else
            return p(7 downto 0);
        end if;
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

    -- the three rounds of the 16-bit hash (spot-checked: every bit's neighbour
    -- correlation <= 0.11 over 32 x 64 element grids)
    function f_h1(k : unsigned(15 downto 0)) return unsigned is
        variable t : unsigned(15 downto 0);
    begin
        t := k xor x"5A3C";
        return t + shift_left(t, 3);
    end function;

    function f_h2(h : unsigned(15 downto 0)) return unsigned is
        variable t : unsigned(15 downto 0);
    begin
        t := h xor shift_right(h, 6);
        return t + shift_left(t, 9) + x"2D71";
    end function;

    function f_h3(h : unsigned(15 downto 0)) return unsigned is
        variable t, u : unsigned(15 downto 0);
    begin
        t := h xor shift_right(h, 5);
        u := t + shift_left(t, 2);
        return u xor shift_right(u, 8);
    end function;

    -- a 6-bit square (frame corners)
    function f_m4(a : unsigned; b : unsigned(3 downto 0)) return unsigned is
        constant n : natural := a'length;
        variable acc : unsigned(n + 3 downto 0);
    begin
        acc := (others => '0');
        for i in 0 to 3 loop
            if b(i) = '1' then
                acc := acc + shift_left(resize(a, n + 4), i);
            end if;
        end loop;
        return acc;
    end function;

    function f_b(b : boolean) return std_logic is
    begin
        if b then return '1'; else return '0'; end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    -- @TABLES_BEGIN
    -- generated by .binnacle_work/gen_tables.py: do not edit by hand
    type t_pal is array (0 to 511) of natural range 0 to 1073741823;
    constant C_PAL : t_pal := (
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        226978352, 224935443, 216577529, 248985117, 187156013, 106443269, 216447544, 249008664,
        387372641, 381188646, 364472818, 430336570, 306678362, 145253898, 366310000, 430383665,
        707111618, 694742603, 661310947, 793040499, 544674483, 222874132, 664985311, 793132642,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        220639797, 229023279, 203871809, 248975904, 170336817, 92785164, 229023279, 249007632,
        373645930, 390412894, 340109954, 430317121, 273039970, 118985240, 390412894, 430381600,
        680705749, 714240701, 612586244, 793000578, 477396676, 170336817, 714240701, 793128513,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        193462784, 156728930, 248950298, 153697752, 192376253, 107479552, 249037312, 203871809,
        319291904, 245824196, 430266932, 238713265, 317118842, 147325440, 430440960, 340109954,
        571998720, 422966152, 792901224, 409793890, 567651572, 225968640, 793248256, 612586244,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        165112412, 245791268, 203871809, 224880048, 249037312, 90697230, 245791268, 249037312,
        262591160, 423948871, 340109954, 382126433, 430440960, 113760796, 423948871, 430440960,
        456501104, 781311630, 612586244, 697666754, 793248256, 159888952, 781311630, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        193423905, 203960777, 220680738, 170442259, 157784633, 102241788, 233320905, 249004562,
        319215170, 341336466, 373726788, 273250854, 247935602, 136849912, 399008146, 430376484,
        570796675, 615039268, 679819911, 477818444, 429286117, 206065136, 730382628, 793119303,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        217527724, 182936004, 248999378, 159872458, 249020908, 84401652, 223824306, 249029110,
        367421784, 298239368, 430365091, 252111252, 430408151, 101169640, 380014947, 430425581,
        667210927, 527796496, 793097542, 436589864, 793182638, 135753169, 691346630, 793217498,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        212384195, 246968788, 249037312, 170465741, 210191932, 86518264, 249057760, 249037312,
        357135750, 426303912, 430440960, 273297818, 352750200, 105401840, 430481857, 430440960,
        647686413, 783924559, 793248256, 477913395, 638915313, 143170015, 793329026, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        154624611, 220639797, 249037312, 248934941, 204000693, 87549451, 232183341, 249037312,
        241615558, 373645930, 430440960, 430236218, 340367722, 107465238, 396733018, 430440960,
        416646028, 680705749, 793248256, 792839795, 613102805, 147296812, 726880948, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        212337152, 207031870, 249037312, 243726885, 173496918, 96993792, 217520696, 249037312,
        355992064, 346430077, 430440960, 420869706, 279360172, 125305344, 367406703, 430440960,
        644350464, 626275066, 793248256, 774105747, 491085657, 182977024, 666131166, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        172529238, 229153188, 248950298, 162081294, 223847847, 82326021, 229153188, 249037312,
        278473389, 390671687, 430266932, 256528925, 380062030, 97018378, 390671687, 430440960,
        489314138, 714758286, 792901224, 445425210, 693539997, 126402067, 714758286, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        249031169, 165112412, 229023279, 201808331, 249037312, 116912640, 249031169, 249037312,
        430428674, 262591160, 390412894, 334934422, 430440960, 166192641, 430428674, 430440960,
        793222660, 456501104, 714240701, 602235180, 793248256, 265800194, 793222660, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        194521532, 224880048, 248958489, 208192956, 179817042, 86509042, 229088686, 249037312,
        321409400, 382126433, 430283314, 348752248, 292000419, 106432997, 389495132, 430440960,
        574135536, 697666754, 792931939, 629870833, 517414726, 145233354, 711356601, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        168321466, 221784468, 181928368, 249042382, 237406761, 87561714, 240656816, 249039337,
        269009268, 375935273, 296223072, 430451099, 407180882, 107489764, 413679967, 430445010,
        471432423, 685285458, 525862081, 793268534, 747776677, 148393416, 760773822, 793257381,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        249037312, 196665926, 225911226, 229152184, 248965656, 82313728, 225911226, 249037312,
        430440960, 325697164, 384189812, 390670703, 430297647, 96993792, 384189812, 430440960,
        793248256, 582712089, 701794535, 714757342, 792961630, 125305344, 701794535, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        187185741, 210191932, 170465820, 212384195, 248979989, 84418057, 223880755, 249039371,
        305689242, 352750200, 273296953, 357135750, 430326314, 100153874, 380127846, 430445078,
        543743796, 638915313, 480008818, 647686413, 793018964, 132674083, 691574477, 793256491,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        156728930, 176656980, 249037312, 216512056, 118985300, 80209429, 196584006, 249037312,
        245824196, 285680296, 430440960, 366439024, 170335912, 92785194, 325535372, 430440960,
        422966152, 503725903, 793248256, 665245407, 274086737, 118985300, 584485655, 793248256);
    type t_style is array (0 to 15) of std_logic_vector(63 downto 0);
    constant C_STYLE : t_style := (
        x"01D3835409A02990",  --  1 starship
        x"001AA0D20AA00A31",  --  2 tactical
        x"012607204D4030C2",  --  3 sixties
        x"001C80D255002A33",  --  4 targeting
        x"00C31102AA002D84",  --  5 alien
        x"000AC4234A168055",  --  6 terminal
        x"01CB009541A00B66",  --  7 glass
        x"01649AAA42A0C677",  --  8 engineering
        x"001B0690A9140A28",  --  9 fleet
        x"01D30102A9A053A9",  -- 10 neon
        x"0127E60A8D0829CA",  -- 11 mainframe
        x"0043048250B688AB",  -- 12 medical
        x"010AA1146800298C",  -- 13 sonar
        x"013102D22A202A3D",  -- 14 cockpit
        x"00CCC902A834550E",  -- 15 synth
        x"009D4A9A42A02A0F");  -- 16 hunter
    -- @TABLES_END

    -- frame margins by style: left, top, left + right, top + bottom (they follow the frame type and stroke)
    type t_marg is array (0 to 15) of unsigned(25 downto 0);
    function f_margins return t_marg is
        variable r  : t_marg;
        variable sv : std_logic_vector(63 downto 0);
        variable t, ml, mt, mlr, mtb : natural;
    begin
        for i in 0 to 15 loop
            sv := C_STYLE(i);
            case sv(14 downto 13) is
                when "00"   => t := 3;
                when "01"   => t := 4;
                when "10"   => t := 6;
                when others => t := 8;
            end case;
            case sv(6 downto 4) is
                when "001"                 => ml := 52;     mt := 32; mlr := 60;        mtb := 40;       -- elbow
                when "010" | "011" | "110" => ml := 10 + t; mt := 18 + t; mlr := 20 + 2 * t; mtb := 28 + 2 * t;
                when "100"                 => ml := 12;     mt := 28; mlr := 24;        mtb := 40;       -- bezel
                when "101"                 => ml := 10 + t; mt := 32; mlr := 20 + 2 * t; mtb := 42 + t;   -- header
                when "111"                 => ml := 10 + 2 * t; mt := 32; mlr := 20 + 4 * t; mtb := 42 + 2 * t;   -- hazard
                when others                => ml := 8;      mt := 8;  mlr := 16;        mtb := 16;
            end case;
            r(i) := to_unsigned(ml, 6) & to_unsigned(mt, 6) & to_unsigned(mlr, 7) & to_unsigned(mtb, 7);
        end loop;
        return r;
    end function;
    constant C_MARG : t_marg := f_margins;
    -- a scope's rings by style row (st_rs) and band (inner .. outer quarter of the radius' octave):
    -- 0 empty, 1 thin ring, 2 solid band, 3 value arc, 4 dashes, 5 ticks, 6 dots, 7 double ring
    type t_rs is array (0 to 15) of unsigned(2 downto 0);
    constant C_RS : t_rs := (
        "001", "101", "111", "000",     -- thin, ticks, double, empty
        "110", "100", "010", "001",     -- dots, dashes, solid, thin
        "011", "010", "001", "101",     -- arc, solid, thin, ticks
        "011", "100", "110", "010");    -- arc, dashes, dots, solid
    -- generator by Density: the largest split size and the pitch-shrink threshold
    type t_dg is array (0 to 15) of natural range 0 to 255;
    function f_smax return t_dg is
        variable r : t_dg;
    begin
        for d in 0 to 15 loop r(d) := 12 - (d * 10) / 16; end loop;
        return r;
    end function;
    function f_psp return t_dg is
        variable r : t_dg;
    begin
        for d in 0 to 15 loop r(d) := 48 + d * 12; end loop;
        return r;
    end function;
    constant C_SMAX : t_dg := f_smax;
    constant C_PSP  : t_dg := f_psp;

    -- ring band styles: 4 sets x 4 picks (0 empty, 1 thin, 2 solid, 3 arc, 4 dashes, 5 ticks, 6 dots, 7 double)
    type t_sm is array (0 to 7) of natural range 0 to 15;
    constant C_SM : t_sm := (8, 8, 5, 11, 4, 12, 6, 10);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_cm  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_rec is array (0 to 255) of std_logic_vector(47 downto 0);
    type t_stk is array (0 to 255) of std_logic_vector(17 downto 0);
    type t_cam is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_rb  is array (0 to 255) of std_logic_vector(7 downto 0);
    type t_ctx is array (0 to 255) of std_logic_vector(63 downto 0);
    signal r_cm  : t_cm  := (others => (others => '0'));
    signal r_rec : t_rec := (others => (others => '0'));
    signal r_stk : t_stk := (others => (others => '0'));
    signal r_cam : t_cam := (others => (others => '0'));
    signal r_rb  : t_rb  := (others => (others => '0'));
    signal r_ctx : t_ctx := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm  : signal is true;
    attribute no_rw_check of r_rec : signal is true;
    attribute no_rw_check of r_stk : signal is true;
    attribute no_rw_check of r_cam : signal is true;
    attribute no_rw_check of r_rb  : signal is true;
    attribute no_rw_check of r_ctx : signal is true;

    signal cm_we   : std_logic := '0';
    signal cm_wa   : unsigned(8 downto 0) := (others => '0');
    signal cm_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal cm_ra   : unsigned(8 downto 0) := (others => '0');
    signal cm_q    : std_logic_vector(7 downto 0) := (others => '0');
    signal rec_we  : std_logic := '0';
    signal rec_wa  : unsigned(4 downto 0) := (others => '0');
    signal rec_wd  : std_logic_vector(47 downto 0) := (others => '0');
    signal rec_ra  : unsigned(4 downto 0) := (others => '0');
    signal rec_q   : std_logic_vector(47 downto 0) := (others => '0');
    signal stk_we  : std_logic := '0';
    signal stk_wa  : unsigned(3 downto 0) := (others => '0');
    signal stk_wd  : std_logic_vector(17 downto 0) := (others => '0');
    signal stk_ra  : unsigned(3 downto 0) := (others => '0');
    signal stk_q   : std_logic_vector(17 downto 0) := (others => '0');
    signal cam_we  : std_logic := '0';
    signal cam_wa  : unsigned(10 downto 0) := (others => '0');
    signal cam_wd  : std_logic_vector(7 downto 0) := (others => '0');
    signal cam_ra  : unsigned(10 downto 0) := (others => '0');
    signal cam_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal rb_we   : std_logic := '0';
    signal rb_wa   : unsigned(5 downto 0) := (others => '0');
    signal rb_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal rb_ra   : unsigned(5 downto 0) := (others => '0');
    signal rb_q    : std_logic_vector(7 downto 0) := (others => '0');
    signal ctx_wp  : unsigned(7 downto 0) := (others => '0');
    signal ctx_ra  : unsigned(7 downto 0) := (others => '0');
    signal ctx_in  : std_logic_vector(63 downto 0) := (others => '0');
    signal ctx_q   : std_logic_vector(63 downto 0) := (others => '0');
    signal pal_ra  : unsigned(8 downto 0) := (others => '0');
    signal pal_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal pal2_ra : unsigned(8 downto 0) := (others => '0');
    signal pal2_q  : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_aam     : unsigned(1 downto 0) := "00";   -- edge ramp: 0 1080 lines, 1 720, 2 SD
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fps     : unsigned(5 downto 0) := to_unsigned(59, 6);
    signal s_ncols   : unsigned(4 downto 0) := to_unsigned(30, 5);
    signal s_wl      : unsigned(10 downto 0) := to_unsigned(1920, 11);
    signal s_ox      : unsigned(4 downto 0) := (others => '0');
    signal s_wlm1    : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_half    : unsigned(10 downto 0) := to_unsigned(960, 11);   -- Mirror folds at this x
    signal s_gw      : unsigned(4 downto 0) := to_unsigned(30, 5);      -- the layout's columns
    signal s_mir     : std_logic := '0';
    signal st_pv     : std_logic_vector(3 downto 0) := (others => '0'); -- scope looks: sweep, cross, hands, pie
    signal st_rs     : unsigned(1 downto 0) := (others => '0');         -- scope rings: a row of C_RS
    -- clock hands: (half width - angle) in 1/1024 turn (angle 0 = 3 o'clock, clockwise; 768 = 12 o'clock),
    -- so a pixel at angle a is on a hand when (a + b) mod 1024 < 2 x half width
    signal b_s    : unsigned(9 downto 0) := to_unsigned(259, 10);   -- 3 - 768
    signal b_m    : unsigned(9 downto 0) := to_unsigned(261, 10);   -- 5 - 768
    signal b_h    : unsigned(9 downto 0) := to_unsigned(264, 10);   -- 8 - 768
    signal b_q    : unsigned(3 downto 0) := (others => '0');        -- minutes to the hour hand's next step
    signal st_th, st_t2 : unsigned(4 downto 0) := (others => '0');  -- t / 2 (rounded up), 2 t
    signal st_cw  : unsigned(4 downto 0) := to_unsigned(7, 5);      -- the slider cap's half width

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end)
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_av1, g_av2 : std_logic := '0';   -- the source avid two clocks late (hsync: s_sy(2))
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Raster
    ---------------------------------------------------------------------------
    signal d_vx   : unsigned(12 downto 0) := (others => '0');
    signal c_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(33 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_lpar : std_logic := '0';
    type t_sy is array (1 to 39) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '1'));

    ---------------------------------------------------------------------------
    -- Controls and per-field state
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fc   : unsigned(15 downto 0) := (others => '0');
    signal s_t    : unsigned(23 downto 0) := (others => '0');
    signal s_fdiv : unsigned(5 downto 0) := (others => '0');
    signal m_s1, m_s10, m_m1, m_m10, m_h1, m_h10 : unsigned(3 downto 0) := (others => '0');
    signal s_gdel : unsigned(3 downto 0) := (others => '0');
    signal s_gst  : std_logic := '0';

    signal s_sty  : unsigned(3 downto 0) := (others => '0');
    signal s_lay  : unsigned(5 downto 0) := (others => '0');
    signal s_dens : unsigned(3 downto 0) := (others => '0');
    signal s_colr : unsigned(3 downto 0) := (others => '0');
    signal st_pal : unsigned(3 downto 0) := (others => '0');
    signal st_ft  : unsigned(2 downto 0) := (others => '0');
    signal st_rnd : unsigned(1 downto 0) := (others => '0');
    signal st_fill: unsigned(1 downto 0) := (others => '0');
    signal st_g2  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal st_t   : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal st_kt  : std_logic_vector(23 downto 0) := (others => '0');
    signal st_pb  : unsigned(1 downto 0) := (others => '0');
    signal st_sb  : unsigned(1 downto 0) := (others => '0');
    signal st_bg  : unsigned(1 downto 0) := (others => '0');
    signal st_blk : unsigned(3 downto 0) := (others => '0');
    signal st_ml, st_mt : unsigned(5 downto 0) := to_unsigned(8, 6);
    signal st_mlr, st_mtb : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal st_g21 : unsigned(4 downto 0) := to_unsigned(5, 5);    -- g2 + 1
    signal st_g220: unsigned(4 downto 0) := to_unsigned(24, 5);   -- g2 + 20
    signal s_inv, s_osc, s_gx : std_logic := '0';   -- S8 fill inverse, S11 Osc, S9 gauges swapped
    signal s_spd  : unsigned(9 downto 0) := to_unsigned(128, 10);
    signal s_k6   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_off  : signed(9 downto 0) := (others => '0');
    signal s_alert: std_logic := '0';
    signal s_palx : unsigned(3 downto 0) := (others => '0');
    signal s_smax : unsigned(3 downto 0) := to_unsigned(12, 4);
    signal s_psp  : unsigned(7 downto 0) := to_unsigned(48, 8);
    signal s_gseed: unsigned(15 downto 0) := (others => '0');
    signal s_a    : unsigned(19 downto 0) := (others => '0');   -- animation time

    ---------------------------------------------------------------------------
    -- Layout generator
    ---------------------------------------------------------------------------
    signal g_st   : unsigned(4 downto 0) := (others => '0');
    attribute fsm_encoding : string;
    attribute fsm_encoding of g_st : signal is "none";
    signal g_x    : unsigned(4 downto 0) := (others => '0');
    signal g_y    : unsigned(3 downto 0) := (others => '0');
    signal g_w    : unsigned(4 downto 0) := (others => '0');   -- width - 1
    signal g_h    : unsigned(3 downto 0) := (others => '0');   -- height - 1
    signal g_sp   : unsigned(4 downto 0) := (others => '0');
    signal g_n    : unsigned(5 downto 0) := (others => '0');
    signal g_step : unsigned(5 downto 0) := (others => '0');
    signal g_hh   : unsigned(15 downto 0) := (others => '0');
    signal g_leaf : std_logic := '0';
    signal g_vert : std_logic := '0';
    signal g_len  : unsigned(4 downto 0) := (others => '0');
    signal g_pos  : unsigned(4 downto 0) := (others => '0');
    signal g_kind : unsigned(2 downto 0) := (others => '0');
    signal g_or, g_frm : std_logic := '0';
    signal g_rx   : unsigned(4 downto 0) := (others => '0');
    signal g_ry   : unsigned(3 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Camera gather
    ---------------------------------------------------------------------------
    signal q_y1, q_y2, q_y3 : unsigned(7 downto 0) := (others => '0');
    signal q_acc  : unsigned(10 downto 0) := (others => '0');
    signal q_row  : unsigned(4 downto 0) := (others => '1');
    signal q_arma, q_armb, q_la, q_lb, q_cpy : std_logic := '0';
    signal q_cx   : unsigned(5 downto 0) := (others => '0');
    signal q_in   : std_logic := '0';
    signal q_ck   : unsigned(6 downto 0) := (others => '0');
    signal q_crow : unsigned(4 downto 0) := (others => '0');
    signal q_cv   : std_logic_vector(2 downto 0) := (others => '0');
    signal q_osc  : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Pixel path: pN_ = valid N clocks after the raster counters
    ---------------------------------------------------------------------------
    signal p1_ux  : signed(12 downto 0) := (others => '0');
    signal p1_uy  : signed(11 downto 0) := (others => '0');
    type t_b12 is array (2 to 6) of std_logic_vector(12 downto 0);
    signal p_b    : t_b12 := (others => (others => '0'));   -- inl & ux(10:0); the row (p1_uy) and the
                                                             -- line parity are read live (they change
                                                             -- only after a line has left S11)
    signal p6_rec : std_logic_vector(47 downto 0) := (others => '0');

    -- S7
    signal p7_lx  : unsigned(10 downto 0) := (others => '0');
    signal p7_ly  : unsigned(9 downto 0) := (others => '0');
    signal p7_lxw, p7_lyw, p7_win, p7_hin : signed(12 downto 0) := (others => '0');
    signal p7_dr  : unsigned(11 downto 0) := (others => '0');
    signal p7_db  : unsigned(10 downto 0) := (others => '0');
    signal p7_w   : unsigned(11 downto 0) := (others => '0');
    signal p7_kind, p7_pxc, p7_pyc, p7_col : unsigned(2 downto 0) := (others => '0');
    signal p7_var : unsigned(3 downto 0) := (others => '0');
    signal p7_seed: unsigned(7 downto 0) := (others => '0');
    signal p7_or, p7_frm, p7_inl, p7_mr : std_logic := '0';
    signal p7_ux  : unsigned(10 downto 0) := (others => '0');

    -- S8
    signal p8_lxe, p8_lye : signed(13 downto 0) := (others => '0');
    signal p8_lxw, p8_lyw, p8_win, p8_hin : signed(12 downto 0) := (others => '0');
    signal p8_cx, p8_cy : unsigned(10 downto 0) := (others => '0');   -- folded frame coordinates
    signal p8_lx  : unsigned(10 downto 0) := (others => '0');
    signal p8_ly  : unsigned(9 downto 0) := (others => '0');
    signal p8_dr  : unsigned(11 downto 0) := (others => '0');
    signal p8_db  : unsigned(10 downto 0) := (others => '0');
    signal p8_w   : unsigned(11 downto 0) := (others => '0');
    signal p8_kind, p8_pxc, p8_pyc, p8_col : unsigned(2 downto 0) := (others => '0');
    signal p8_var : unsigned(3 downto 0) := (others => '0');
    signal p8_seed: unsigned(7 downto 0) := (others => '0');
    signal p8_or, p8_frm, p8_inl, p8_mr : std_logic := '0';
    signal p8_ux  : unsigned(10 downto 0) := (others => '0');

    -- S9
    signal p9_ex  : unsigned(6 downto 0) := (others => '0');
    signal p9_ey  : unsigned(7 downto 0) := (others => '0');
    signal p9_fx, p9_fy : unsigned(10 downto 0) := (others => '0');
    signal p9_nx  : unsigned(6 downto 0) := (others => '0');
    signal p9_pxs, p9_pys : unsigned(10 downto 0) := (others => '0');
    signal p9_val, p9_inr : std_logic := '0';
    signal p9_frc : unsigned(1 downto 0) := (others => '0');   -- 0 none, 1 bar, 2 line, 3 fill
    signal p9_frci: unsigned(2 downto 0) := (others => '0');
    signal p9_bgd : std_logic := '0';
    signal p9_kind, p9_pxc, p9_col : unsigned(2 downto 0) := (others => '0');
    signal p9_var : unsigned(3 downto 0) := (others => '0');
    signal p9_seed: unsigned(7 downto 0) := (others => '0');
    signal p9_or, p9_inl, p9_mr : std_logic := '0';
    signal p9_fm, p10_fm, p11_fm : unsigned(1 downto 0) := (others => '0');   -- frame corner: 0 none, 1 elbow, 2 fillet, 3 bezel
    signal p9_fqx, p9_fqy, p10_fqx, p10_fqy : unsigned(5 downto 0) := (others => '0');   -- its offsets from the centre
    signal p9_ux  : unsigned(10 downto 0) := (others => '0');

    -- S10
    signal p10_ax, p10_ay : unsigned(9 downto 0) := (others => '0');
    signal p10_hbx, p10_hby1, p10_hby20 : signed(11 downto 0) := (others => '0');   -- 2 hp - g2 (- 1, - 20)
    signal p10_fx, p10_fy : unsigned(10 downto 0) := (others => '0');
    signal p10_h   : unsigned(15 downto 0) := (others => '0');
    signal p10_bhx, p10_bhy : signed(10 downto 0) := (others => '0');
    signal p10_rr  : unsigned(9 downto 0) := (others => '0');
    signal p10_val, p10_inr, p10_inl, p10_or : std_logic := '0';
    signal p10_sxn, p10_syn, p10_grid, p10_blipd : std_logic := '0';   -- scope quadrant, crosshair; trace grid
    signal p10_kind, p10_pxc, p10_col : unsigned(2 downto 0) := (others => '0');
    signal p10_var : unsigned(3 downto 0) := (others => '0');
    signal p10_seed: unsigned(7 downto 0) := (others => '0');
    signal p10_frc : unsigned(1 downto 0) := (others => '0');
    signal p10_frci: unsigned(2 downto 0) := (others => '0');
    signal p10_bgd : std_logic := '0';

    -- S11
    signal p11_h   : unsigned(15 downto 0) := (others => '0');
    signal p11_qx, p11_qy : unsigned(9 downto 0) := (others => '0');
    signal p11_rr  : unsigned(9 downto 0) := (others => '0');   -- radius - 1
    signal p11_rsq, p11_sq : std_logic := '0';
    signal p11_oxb, p11_oyb, p11_ext, p11_eyt, p11_acen : std_logic := '0';
    signal p11_posb, p11_len : unsigned(10 downto 0) := (others => '0');
    signal p11_seg, p11_warn : std_logic := '0';
    signal p11_sxn, p11_syn : std_logic := '0';
    signal p11_pie : unsigned(7 downto 0) := (others => '0');
    signal p11_r34 : std_logic := '0';
    signal p11_grid: std_logic := '0';
    signal p11_fx  : unsigned(9 downto 0) := (others => '0');
    signal p11_cm  : std_logic_vector(10 downto 0) := (others => '0');   -- inl inr frc frci - - bgd lp

    -- S12
    signal p12_h   : unsigned(15 downto 0) := (others => '0');
    signal p12_len : unsigned(8 downto 0) := (others => '0');

    -- scalars carried S11 .. S12
    type t_k3 is array (11 to 12) of unsigned(2 downto 0);
    signal pd_kind : t_k3 := (others => (others => '0'));
    signal pd_col  : t_k3 := (others => (others => '0'));
    type t_k4 is array (11 to 12) of unsigned(3 downto 0);
    signal pd_var  : t_k4 := (others => (others => '0'));
    type t_s8 is array (11 to 12) of unsigned(7 downto 0);
    signal pd_seed : t_s8 := (others => (others => '0'));
    signal pd_val  : std_logic_vector(11 to 12) := (others => '0');

    -- distance (corners): max(mx, (62 mx + 16 mn) / 64, (56 mx + 32 mn) / 64, 45 (mx + mn) / 64), within 0.9 %
    -- CORDIC S12 .. S22 (k0 = the fold at S12, k1 .. k8 = the rotations at S13 .. S20)
    signal k0_x : unsigned(13 downto 0) := (others => '0');
    signal k0_y : signed(14 downto 0) := (others => '0');
    signal k1_x : unsigned(13 downto 0) := (others => '0');
    signal k1_y : signed(14 downto 0) := (others => '0');
    signal k2_x : unsigned(13 downto 0) := (others => '0');
    signal k2_y : signed(13 downto 0) := (others => '0');
    signal k3_x : unsigned(13 downto 0) := (others => '0');
    signal k3_y : signed(12 downto 0) := (others => '0');
    signal k4_x : unsigned(13 downto 0) := (others => '0');
    signal k4_y : signed(11 downto 0) := (others => '0');
    signal k5_x : unsigned(13 downto 0) := (others => '0');
    signal k5_y : signed(10 downto 0) := (others => '0');
    signal k6_x : unsigned(13 downto 0) := (others => '0');
    signal k6_y : signed(9 downto 0) := (others => '0');
    signal k7_x : unsigned(13 downto 0) := (others => '0');
    signal k7_y : signed(8 downto 0) := (others => '0');
    signal k8_x : unsigned(13 downto 0) := (others => '0');
    signal c_sw, c_sx, c_sy : std_logic_vector(12 to 21) := (others => '0');
    -- the rotations' decisions (y >= 0), first in the high bit, toward the angle table
    signal k1_d : std_logic_vector(0 downto 0) := (others => '0');
    signal k2_d : std_logic_vector(1 downto 0) := (others => '0');
    signal k3_d : std_logic_vector(2 downto 0) := (others => '0');
    signal k4_d : std_logic_vector(3 downto 0) := (others => '0');
    signal k5_d : std_logic_vector(4 downto 0) := (others => '0');
    signal k6_d : std_logic_vector(5 downto 0) := (others => '0');
    signal k7_d : std_logic_vector(6 downto 0) := (others => '0');
    type t_atan is array (0 to 255) of natural range 0 to 255;
    -- the octant's angle (1/1024 turn, 0 .. 128) for each set of eight decisions: the sum of
    -- +-atan(2^-i) (302, 160, 81, 41, 20, 10, 5, 3 in 1/4096 turn), over 4 (floor), held to 0 .. 128
    constant C_ATAN : t_atan := (
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   2,   3,   4,
          0,   0,   0,   0,   0,   2,   3,   4,   5,   7,   8,   9,  10,  12,  13,  14,
         16,  17,  18,  20,  21,  22,  23,  25,  26,  27,  28,  30,  31,  32,  33,  35,
         36,  37,  38,  40,  41,  42,  43,  45,  46,  47,  48,  50,  51,  52,  53,  55,
         56,  58,  59,  60,  61,  63,  64,  65,  66,  68,  69,  70,  71,  73,  74,  75,
         75,  77,  78,  79,  80,  82,  83,  84,  85,  87,  88,  89,  90,  92,  93,  94,
         96,  97,  98, 100, 101, 102, 103, 105, 106, 107, 108, 110, 111, 112, 113, 115,
        116, 117, 118, 120, 121, 122, 123, 125, 126, 127, 128, 128, 128, 128, 128, 128,
        128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128);
    signal c20_q  : std_logic_vector(7 downto 0) := (others => '0');
    -- the blip disc (octagonal distance max + min / 2 < 11 from the 32-unit camera cell's centre): its
    -- width on each row of the cell
    type t_blipw is array (0 to 31) of unsigned(4 downto 0);
    constant C_BLIPW : t_blipw := (
        to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(2, 5), to_unsigned(4, 5), to_unsigned(6, 5),
        to_unsigned(8, 5), to_unsigned(8, 5), to_unsigned(9, 5), to_unsigned(9, 5), to_unsigned(10, 5), to_unsigned(10, 5), to_unsigned(11, 5), to_unsigned(11, 5),
        to_unsigned(11, 5), to_unsigned(11, 5), to_unsigned(10, 5), to_unsigned(10, 5), to_unsigned(9, 5), to_unsigned(9, 5), to_unsigned(8, 5), to_unsigned(8, 5),
        to_unsigned(6, 5), to_unsigned(4, 5), to_unsigned(2, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5), to_unsigned(0, 5));
    signal c21_t1, c21_t2 : unsigned(13 downto 0) := (others => '0');
    signal c21_t  : unsigned(7 downto 0) := (others => '0');   -- the octant's angle, 1/1024 turn
    signal c22_r  : unsigned(12 downto 0) := (others => '0');  -- radius, 1/8 units
    signal c22_t  : unsigned(9 downto 0) := (others => '0');   -- angle, 1/1024 turn (0 = +x, clockwise)

    -- values
    signal v12_cam, v13_cam, v14_cam : unsigned(7 downto 0) := (others => '0');
    signal v13_pa, v13_pb : unsigned(8 downto 0) := (others => '0');
    type t_l9 is array (13 to 18) of unsigned(8 downto 0);
    signal vd_len  : t_l9 := (others => (others => '0'));
    signal v14_vi, v15_vi, v16_vi : unsigned(7 downto 0) := (others => '0');
    signal v13_thr, v14_thr, v15_thr, v16_thr, v17_thr, v18_thr : unsigned(7 downto 0) := (others => '0');
    signal v13_blk, v14_blk, v15_blk, v16_blk, v17_blk, v18_blk : std_logic := '0';
    signal v15_d   : signed(9 downto 0) := (others => '0');
    signal v16_p0, v16_p1 : signed(13 downto 0) := (others => '0');   -- d x K6 (sixteenths), two halves
    signal v16_q   : signed(10 downto 0) := (others => '0');            -- vi + ripple
    signal v17_m   : signed(10 downto 0) := (others => '0');
    signal v18_lev : unsigned(7 downto 0) := (others => '0');
    signal v19_ml, v19_mh : unsigned(12 downto 0) := (others => '0');
    signal v19_lit, v20_lit, v21_lit, v22_lit, v13_pol : std_logic := '0';
    signal v20_ll, v21_ll, v22_ll, v21_lo, v21_hi : unsigned(10 downto 0) := (others => '0');
    signal v22_lo, v22_hi : signed(12 downto 0) := (others => '0');   -- the trace's stroke

    -- S20 .. S31
    signal f20_c  : std_logic_vector(63 downto 0) := (others => '0');
    signal f21_cm : std_logic_vector(10 downto 0) := (others => '0');
    signal f21_kind, f21_col : unsigned(2 downto 0) := (others => '0');
    signal f21_var : unsigned(3 downto 0) := (others => '0');
    signal f21_fill, f21_cap, f21_seg, f21_warn, f21_acen : std_logic := '0';
    signal f21_val, f21_sq, f21_bin, f21_rsq, f21_iin : std_logic := '0';
    signal f21_fm, f22_fm : unsigned(1 downto 0) := (others => '0');
    signal f21_sdo, f21_sdi : signed(7 downto 0) := (others => '0');    -- signed distance to the edges, 1/8 units
    signal f21_lit : std_logic := '0';
    signal f21_ctr, f21_hh, f21_hm, f21_hs, f21_swl, f21_sw1, f21_sw2, f21_pie, f21_r34 : std_logic := '0';
    signal f21_dash, f21_tick, f21_dot, f21_thin, f21_dbl, f21_tickz, f21_dotz, f21_blip, f21_cross : std_logic := '0';
    signal f21_rs  : unsigned(2 downto 0) := (others => '0');
    signal f21_tl, f21_grid : std_logic := '0';
    signal f22_cm : std_logic_vector(10 downto 0) := (others => '0');
    signal f22_pi, f22_pr : unsigned(5 downto 0) := (others => '0');   -- inside / ring colour: on, index, level
    signal f22_co, f22_ci : unsigned(3 downto 0) := (others => '0');   -- outer / inner coverage, eighths
    signal f23_ia, f23_ib : unsigned(8 downto 0) := (others => '0');
    signal f23_cv, f24_cv, f25_cv, f26_cv, f27_cv : unsigned(3 downto 0) := (others => '0');
    signal f26_a, f26_b : std_logic_vector(31 downto 0) := (others => '0');
    signal f27_yd : signed(10 downto 0) := (others => '0');
    signal f27_yb, f28_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal f27_u, f27_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f28_yp : signed(14 downto 0) := (others => '0');
    signal f29_y, f30_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal w_u0, w_u1, w_u2, w_u3, w_v0, w_v1, w_v2, w_v3, f30_u, f30_v : unsigned(9 downto 0) := to_unsigned(512, 10);


    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_sd <= '1'; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); s_aam <= "10";
                when 5 | 6 | 14 =>
                    s_sd <= '0'; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); s_aam <= "01";
                when others =>
                    s_sd <= '0'; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_aam <= "00";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fps <= to_unsigned(59, 6);
                when 1 | 5 | 8 | 12          => s_fps <= to_unsigned(49, 6);
                when 11                      => s_fps <= to_unsigned(24, 6);
                when 3 | 9                   => s_fps <= to_unsigned(23, 6);
                when others                  => s_fps <= to_unsigned(29, 6);
            end case;
            if s_sd = '1' then
                s_ncols <= to_unsigned(22, 5); s_wl <= to_unsigned(1408, 11); s_ox <= to_unsigned(16, 5);
                s_wlm1 <= to_unsigned(1407, 11); s_half <= to_unsigned(704, 11);
            else
                s_ncols <= to_unsigned(30, 5); s_wl <= to_unsigned(1920, 11); s_ox <= (others => '0');
                s_wlm1 <= to_unsigned(1919, 11); s_half <= to_unsigned(960, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid: starts 5 or 6 clocks after the source's first avid rise
    -- of the line, whichever keeps the hsync -> start parity at the source's
    -- usual value (saturating vote), ends after the timing's width or at hsync.
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            -- (from the source's syncs two clocks late: the latency's padding to a multiple of 4,
            -- taken here on 2 bits rather than on the colour path)
            g_hsq <= s_sy(2)(0);
            g_hsr <= g_hsq and not s_sy(2)(0);
            g_av1 <= data_in.avid; g_av2 <= g_av1;
            g_avq <= g_av2;
            g_avr <= g_av2 and not g_avq;
            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Raster: virtual x (half units, rests at 0 between lines), virtual line
    -- (Q.8, the next line's value is ready before its first pixel), field event
    ---------------------------------------------------------------------------
    p_ras : process(clk)
    begin
        if rising_edge(clk) then
            if g_avid = '1' then
                d_vx <= d_vx + resize(s_vstep_x, 13);
            else
                d_vx <= (others => '0');
            end if;
            s_av <= s_av(32 downto 1) & g_avid;
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 39 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;
            if s_fld = '1' then
                c_vy   <= (others => '0');
                s_lpar <= '0';
            elsif s_av(12) = '1' and s_av(11) = '0' then   -- after the line's last pixel has left S11
                c_vy   <= c_vy + resize(s_vstep_y, 19);
                s_lpar <= not s_lpar;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Controls: held knobs (4-count deadband) latched each field, decoded
    -- free-running; time, the elapsed-time clock, the counters
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_b   : unsigned(6 downto 0);
        variable v_s   : unsigned(10 downto 0);
        variable v_o   : signed(10 downto 0);
        variable v_p12 : unsigned(9 downto 0);
        variable v_sv  : std_logic_vector(63 downto 0);
        variable v_mg  : unsigned(25 downto 0);
    begin
        if rising_edge(clk) then
            s_gst <= '0';
            if s_fld = '1' then
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                if s_nf /= 15 then
                    s_nf  <= s_nf + 1;
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_sw <= registers_in(6)(4 downto 0);
                s_fc <= s_fc + 1;
                s_t  <= s_t + resize(s_spd, 24);
                -- elapsed-time clock
                if s_fdiv >= s_fps then
                    s_fdiv <= (others => '0');
                    -- the clock face: 17 a second (60 = 1020, set back to 12 at each minute), the minute
                    -- hand 17 a minute, the hour hand 17 every 12 minutes, all set back to 12 at midnight
                    b_s <= b_s - 17;
                    if m_s1 = 9 and m_s10 = 5 then
                        b_s <= to_unsigned(259, 10);
                        b_m <= b_m - 17;
                        if b_q = 11 then b_q <= (others => '0'); b_h <= b_h - 17; else b_q <= b_q + 1; end if;
                        if m_m1 = 9 and m_m10 = 5 then
                            b_m <= to_unsigned(261, 10);
                            if m_h10 = 2 and m_h1 = 3 then b_h <= to_unsigned(264, 10); b_q <= (others => '0'); end if;
                        end if;
                    end if;
                    if m_s1 = 9 then
                        m_s1 <= (others => '0');
                        if m_s10 = 5 then
                            m_s10 <= (others => '0');
                            if m_m1 = 9 then
                                m_m1 <= (others => '0');
                                if m_m10 = 5 then
                                    m_m10 <= (others => '0');
                                    if m_h1 = 9 or (m_h10 = 2 and m_h1 = 3) then
                                        m_h1 <= (others => '0');
                                        if m_h10 = 2 then m_h10 <= (others => '0'); else m_h10 <= m_h10 + 1; end if;
                                    else
                                        m_h1 <= m_h1 + 1;
                                    end if;
                                else
                                    m_m10 <= m_m10 + 1;
                                end if;
                            else
                                m_m1 <= m_m1 + 1;
                            end if;
                        else
                            m_s10 <= m_s10 + 1;
                        end if;
                    else
                        m_s1 <= m_s1 + 1;
                    end if;
                else
                    s_fdiv <= s_fdiv + 1;
                end if;
                s_gdel <= to_unsigned(1, 4);
            elsif s_gdel /= 0 then
                s_gdel <= s_gdel + 1;
                if s_gdel = 15 then
                    s_gst <= '1';
                end if;
            end if;

            -- free-running decode
            s_sty  <= s_h1(9 downto 6);
            s_lay  <= s_h2(9 downto 4);
            s_dens <= s_h3(9 downto 6);
            s_colr <= s_h4(9 downto 6);
            v_sv   := C_STYLE(to_integer(s_sty));
            st_pal <= unsigned(v_sv(3 downto 0)) + s_colr;
            st_ft  <= unsigned(v_sv(6 downto 4));
            st_rnd <= unsigned(v_sv(8 downto 7));
            st_pv  <= v_sv(54 downto 51) xor (3 downto 0 => s_sw(0));            -- S7: the scopes' faces swapped
            st_rs  <= unsigned(v_sv(56 downto 55)) xor (1 downto 0 => s_sw(2));  -- S9: their rings too
            -- Mirror: the layout for the left half, folded onto the right
            s_mir <= s_sw(3);
            if s_mir = '1' then s_gw <= shift_right(s_ncols, 1); else s_gw <= s_ncols; end if;
            st_th <= resize(st_t(3 downto 1), 5) + resize(st_t(0 downto 0), 5);
            st_t2 <= resize(st_t & '0', 5);
            st_cw <= resize(st_t, 5) + 3;
            if s_sw(1) = '1' then
                case v_sv(10 downto 9) is
                    when "00"   => st_fill <= "01";
                    when "01"   => st_fill <= "00";
                    when others => st_fill <= unsigned(v_sv(10 downto 9));
                end case;
            else
                st_fill <= unsigned(v_sv(10 downto 9));
            end if;
            st_g2  <= resize(unsigned(v_sv(12 downto 11)) & '0', 4) + 2;
            case v_sv(14 downto 13) is
                when "00"   => st_t <= to_unsigned(3, 4);
                when "01"   => st_t <= to_unsigned(4, 4);
                when "10"   => st_t <= to_unsigned(6, 4);
                when others => st_t <= to_unsigned(8, 4);
            end case;
            st_kt   <= v_sv(38 downto 15);
            st_pb   <= unsigned(v_sv(40 downto 39));
            st_sb   <= unsigned(v_sv(42 downto 41));
            st_bg   <= unsigned(v_sv(46 downto 45));
            case v_sv(50 downto 49) is
                when "00"   => st_blk <= to_unsigned(0, 4);
                when "01"   => st_blk <= to_unsigned(1, 4);
                when "10"   => st_blk <= to_unsigned(2, 4);
                when others => st_blk <= to_unsigned(4, 4);
            end case;
            -- frame margins (left, top) and the sums left + right, top + bottom, from the style
            v_mg := C_MARG(to_integer(s_sty));
            st_ml  <= v_mg(25 downto 20); st_mt  <= v_mg(19 downto 14);
            st_mlr <= v_mg(13 downto 7);  st_mtb <= v_mg(6 downto 0);
            st_g21  <= resize(st_g2, 5) + 1;
            st_g220 <= resize(st_g2, 5) + 20;
            s_inv  <= s_sw(1);
            s_gx   <= s_sw(2);
            s_osc  <= s_sw(4);
            -- Motion: 1/4 .. 4 x (1 x at the middle)
            v_b   := "1000000" + resize(s_h5(7 downto 2), 7);
            v_s   := shift_left(resize(v_b, 11), to_integer(s_h5(9 downto 8)));
            s_spd <= v_s(10 downto 1);
            s_a   <= s_t(23 downto 4);
            -- Camera 0 .. 32 / 32
            s_k6  <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
            -- Level: -256 .. +255 on every value
            v_p12 := s_g12(12 downto 3);
            v_o   := signed('0' & v_p12) - 512;
            s_off <= v_o(10 downto 1);
            if v_p12 >= 920 then s_alert <= '1'; else s_alert <= '0'; end if;
            if s_alert = '1' and s_fc(4) = '1' then
                s_palx <= to_unsigned(15, 4);
            else
                s_palx <= st_pal;
            end if;
            -- generator parameters
            s_smax <= to_unsigned(C_SMAX(to_integer(s_dens)), 4);
            s_psp  <= to_unsigned(C_PSP(to_integer(s_dens)), 8);
            s_gseed <= s_lay & s_sty & s_mir & "10101";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Layout generator (vertical blanking). A guillotine splitter: pop a
    -- rectangle, hash, then split it (push one half, keep the other) or make
    -- it a panel: a record and its cells in the map.
    ---------------------------------------------------------------------------
    p_gen : process(clk)
        variable v_key  : unsigned(15 downto 0);
        variable v_w1   : unsigned(4 downto 0);
        variable v_h1   : unsigned(4 downto 0);
        variable v_cv, v_ch, v_force, v_want, v_room, v_vert, v_big, v_sq : boolean;
        variable v_m    : unsigned(3 downto 0);
        variable v_prod : unsigned(8 downto 0);
        variable v_pos  : unsigned(4 downto 0);
        variable v_k    : unsigned(2 downto 0);
        variable v_i    : natural range 0 to 7;
        variable v_pxc, v_pyc : unsigned(2 downto 0);
        variable v_small, v_vsm : boolean;
        variable v_stk : unsigned(17 downto 0);
        variable v_p13 : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            cm_we  <= '0';
            rec_we <= '0';
            stk_we <= '0';
            v_w1 := g_w + 1;
            v_h1 := resize(g_h, 5) + 1;
            case to_integer(g_st) is
                when 0 =>   -- idle
                    if s_gst = '1' then
                        g_st <= to_unsigned(1, 5);
                    end if;
                when 1 =>   -- start: the whole grid
                    g_x <= (others => '0'); g_y <= (others => '0');
                    g_w <= s_gw - 1; g_h <= to_unsigned(15, 4);
                    g_sp <= (others => '0'); g_n <= (others => '0'); g_step <= (others => '0');
                    g_leaf <= '0';
                    g_st <= to_unsigned(2, 5);
                when 2 =>   -- hash round 1
                    v_key := s_gseed xor (g_step & "0000000000") xor ("0000000" & g_x & g_y)
                             xor ("000000" & g_leaf & "000000000");
                    g_hh <= f_h1(v_key);
                    g_st <= to_unsigned(3, 5);
                when 3 =>
                    g_hh <= f_h2(g_hh);
                    g_st <= to_unsigned(4, 5);
                when 4 =>
                    g_hh <= f_h3(g_hh);
                    g_step <= g_step + 1;
                    if g_leaf = '1' then
                        g_st <= to_unsigned(9, 5);
                    else
                        g_st <= to_unsigned(5, 5);
                    end if;
                when 5 =>   -- split or not
                    v_cv    := g_w /= 0;
                    v_ch    := g_h /= 0;
                    v_force := v_w1 > s_smax or v_h1 > s_smax;
                    v_want  := v_force or g_hh(7 downto 0) < s_psp;
                    v_room  := (resize(g_n, 7) + resize(g_sp, 7) + 2) <= 32 and g_sp < 15;
                    if v_want and v_room and (v_cv or v_ch) then
                        if v_cv and v_ch then
                            case st_sb is
                                when "00" =>
                                    v_vert := v_w1 > v_h1 or (v_w1 = v_h1 and g_hh(8) = '1');
                                when "01" =>
                                    v_vert := shift_left(v_w1, 1) >= v_h1;
                                when "10" =>
                                    v_vert := v_w1 >= shift_left(v_h1, 1);
                                when others =>
                                    v_vert := g_hh(8) = '1';
                            end case;
                        else
                            v_vert := v_cv;
                        end if;
                        if v_vert then
                            g_vert <= '1'; g_len <= v_w1;
                        else
                            g_vert <= '0'; g_len <= v_h1;
                        end if;
                        g_st <= to_unsigned(6, 5);
                    else
                        g_leaf <= '1';
                        g_st <= to_unsigned(2, 5);
                    end if;
                when 6 =>   -- where
                    v_m    := to_unsigned(C_SM(to_integer(g_hh(10 downto 8))), 4);
                    v_p13  := f_m4(g_len, v_m);
                    v_prod := v_p13(8 downto 0);
                    v_pos  := v_prod(8 downto 4);
                    if v_pos = 0 then
                        v_pos := to_unsigned(1, 5);
                    elsif v_pos >= g_len then
                        v_pos := g_len - 1;
                    end if;
                    g_pos <= v_pos;
                    g_st <= to_unsigned(7, 5);
                when 7 =>   -- push the far part, keep the near one
                    stk_we <= '1';
                    stk_wa <= g_sp(3 downto 0);
                    if g_vert = '1' then
                        v_stk := (g_x + g_pos) & g_y & (g_w - g_pos) & g_h;
                        stk_wd <= std_logic_vector(v_stk);
                        g_w <= g_pos - 1;
                    else
                        v_stk := g_x & (g_y + g_pos(3 downto 0)) & g_w & (g_h - g_pos(3 downto 0));
                        stk_wd <= std_logic_vector(v_stk);
                        g_h <= g_pos(3 downto 0) - 1;
                    end if;
                    g_sp <= g_sp + 1;
                    g_st <= to_unsigned(2, 5);
                when 9 =>   -- a panel: its kind
                    v_i := to_integer(g_hh(2 downto 0));
                    case v_i is
                        when 0      => v_k := unsigned(st_kt(2 downto 0));
                        when 1      => v_k := unsigned(st_kt(5 downto 3));
                        when 2      => v_k := unsigned(st_kt(8 downto 6));
                        when 3      => v_k := unsigned(st_kt(11 downto 9));
                        when 4      => v_k := unsigned(st_kt(14 downto 12));
                        when 5      => v_k := unsigned(st_kt(17 downto 15));
                        when 6      => v_k := unsigned(st_kt(20 downto 18));
                        when others => v_k := unsigned(st_kt(23 downto 21));
                    end case;
                    v_big := g_w /= 0 and g_h /= 0;
                    -- a scope wants a squarish panel two cells or more each way; a trace two or more across
                    v_sq  := resize(v_w1, 6) <= shift_left(resize(v_h1, 6), 1) and resize(v_h1, 6) <= shift_left(resize(v_w1, 6), 1);
                    if v_k = K_POL and not (v_sq and v_big) then
                        if g_w = 0 or g_h = 0 then v_k := K_MTR; else v_k := K_TRC; end if;
                    end if;
                    if v_k = K_TRC and g_w = 0 then v_k := K_MTR; end if;
                    g_kind <= v_k;
                    if v_k = K_TRC or v_h1 > v_w1 or (v_h1 = v_w1 and g_hh(3) = '1') then
                        g_or <= '0';
                    else
                        g_or <= '1';
                    end if;
                    if v_big then g_frm <= '1'; else g_frm <= '0'; end if;
                    g_st <= to_unsigned(10, 5);
                when 10 =>   -- pitches; the record
                    v_small := s_dens >= 8;
                    v_vsm   := s_dens >= 12;
                    v_pxc := "001"; v_pyc := "001";
                    case g_kind is
                        when K_POL | K_TRC =>   -- one instrument filling the panel
                            v_pxc := "111"; v_pyc := "111";
                        when K_MTR =>
                            if v_vsm or st_pb = 0 then
                                v_pxc := "000";
                            elsif v_small or g_hh(5) = '1' then
                                v_pxc := "001";
                            else
                                v_pxc := "010";
                            end if;
                            if g_or = '0' then
                                v_pyc := "111";
                            else
                                v_pyc := v_pxc; v_pxc := "111";
                            end if;
                        when K_LIT =>
                            if v_small or g_hh(5) = '1' or st_pb = 0 then v_pxc := "000"; else v_pxc := "001"; end if;
                            v_pyc := v_pxc;
                        when others =>
                            if v_small then v_pxc := "001"; else v_pxc := "010"; end if;
                            v_pyc := v_pxc;
                    end case;
                    rec_we <= '1';
                    rec_wa <= g_n(4 downto 0);
                    rec_wd <= "0000" & g_frm & g_or & std_logic_vector(g_hh(15 downto 8)) & std_logic_vector("001" + resize(g_hh(13 downto 12), 3))
                              & std_logic_vector(g_hh(11 downto 8)) & std_logic_vector(v_pyc) & std_logic_vector(v_pxc)
                              & std_logic_vector(g_kind) & std_logic_vector(g_h) & std_logic_vector(g_w)
                              & std_logic_vector(g_y) & std_logic_vector(g_x);
                    g_rx <= g_x;
                    g_ry <= g_y;
                    g_st <= to_unsigned(11, 5);
                when 11 =>   -- its cells
                    cm_we <= '1';
                    cm_wa <= g_ry & g_rx;
                    cm_wd <= "000" & std_logic_vector(g_n(4 downto 0));
                    if g_rx = g_x + g_w then
                        g_rx <= g_x;
                        if g_ry = g_y + g_h then
                            g_n <= g_n + 1;
                            g_st <= to_unsigned(12, 5);
                        else
                            g_ry <= g_ry + 1;
                        end if;
                    else
                        g_rx <= g_rx + 1;
                    end if;
                when 12 =>   -- next rectangle
                    g_leaf <= '0';
                    if g_sp = 0 then
                        g_st <= to_unsigned(16, 5);
                    else
                        stk_ra <= g_sp(3 downto 0) - 1;
                        g_st <= to_unsigned(13, 5);
                    end if;
                when 13 =>
                    g_st <= to_unsigned(14, 5);
                when 14 =>
                    g_st <= to_unsigned(15, 5);
                when 15 =>
                    g_x <= unsigned(stk_q(17 downto 13));
                    g_y <= unsigned(stk_q(12 downto 9));
                    g_w <= unsigned(stk_q(8 downto 4));
                    g_h <= unsigned(stk_q(3 downto 0));
                    g_sp <= g_sp - 1;
                    g_st <= to_unsigned(2, 5);
                when others =>   -- done until the next field
                    g_st <= (others => '0');
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rcm : process(clk)
    begin
        if rising_edge(clk) then
            if cm_we = '1' then
                r_cm(to_integer(cm_wa)) <= cm_wd;
            end if;
            cm_q <= r_cm(to_integer(cm_ra));
        end if;
    end process;

    p_rrec : process(clk)
    begin
        if rising_edge(clk) then
            if rec_we = '1' then
                r_rec(to_integer(rec_wa)) <= rec_wd;
            end if;
            rec_q <= r_rec(to_integer(rec_ra));
        end if;
    end process;

    p_rstk : process(clk)
    begin
        if rising_edge(clk) then
            if stk_we = '1' then
                r_stk(to_integer(stk_wa)) <= stk_wd;
            end if;
            stk_q <= r_stk(to_integer(stk_ra));
        end if;
    end process;

    p_rcam : process(clk)
    begin
        if rising_edge(clk) then
            if cam_we = '1' then
                r_cam(to_integer(cam_wa)) <= cam_wd;
            end if;
            cam_q <= r_cam(to_integer(cam_ra));
        end if;
    end process;

    p_rrb : process(clk)
    begin
        if rising_edge(clk) then
            if rb_we = '1' then
                r_rb(to_integer(rb_wa)) <= rb_wd;
            end if;
            rb_q <= r_rb(to_integer(rb_ra));
        end if;
    end process;

    p_rctx : process(clk)
    begin
        if rising_edge(clk) then
            r_ctx(to_integer(ctx_wp)) <= ctx_in;
            ctx_wp <= ctx_wp + 1;
            ctx_ra <= ctx_wp - 8;
            ctx_q  <= r_ctx(to_integer(ctx_ra));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            pal_q  <= "00" & std_logic_vector(to_unsigned(C_PAL(to_integer(pal_ra)), 30));
            pal2_q <= "00" & std_logic_vector(to_unsigned(C_PAL(to_integer(pal2_ra)), 30));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Camera gather: luma (or Osc) through a one-pole filter along the line;
    -- on the first line at or past 8 units into each 32-unit cell row the
    -- value at each cell's end goes to the row buffer, on the first line at or
    -- past 24 the two are averaged back into it, and in the horizontal
    -- blanking after that line the row is copied into the camera grid.
    ---------------------------------------------------------------------------
    p_gat : process(clk)
        variable v_y  : unsigned(7 downto 0);
        variable v_d  : signed(11 downto 0);
        variable v_ux : unsigned(10 downto 0);
        variable v_uy : unsigned(9 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_t1, v_t2 : unsigned(7 downto 0);
        variable v_q  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            q_y1 <= unsigned(data_in.y(9 downto 2));
            q_y2 <= q_y1;
            -- the Osc source: two slow triangle fields crossing
            v_ux := unsigned(p1_ux(10 downto 0));
            v_uy := unsigned(p1_uy(9 downto 0));
            v_t1 := f_tri(v_ux(10 downto 2) + s_a(11 downto 3));
            v_t2 := f_tri(resize(v_uy(9 downto 1), 9) + resize(v_ux(10 downto 3), 9) - s_a(12 downto 4));
            v_s  := resize(v_t1, 9) + resize(v_t2, 9);
            q_osc <= v_s(8 downto 1);
            if s_osc = '1' then
                q_y3 <= q_osc;
            else
                q_y3 <= q_y2;
            end if;
            v_d   := signed(resize(q_y3 & "000", 12)) - signed(resize(q_acc, 12));
            v_q   := signed(resize(q_acc, 12)) + shift_right(v_d, 3);
            q_acc <= unsigned(v_q(10 downto 0));

            -- the line's role, decided at its first pixel
            rb_we  <= '0';
            cam_we <= '0';
            if s_av(1) = '1' and s_av(2) = '0' then
                q_la <= '0';
                q_lb <= '0';
                if p1_uy >= 0 and p1_uy < 1024 then
                    if unsigned(p1_uy(9 downto 5)) /= q_row then
                        q_row  <= unsigned(p1_uy(9 downto 5));
                        q_arma <= '1';
                        q_armb <= '1';
                        if p1_uy(4 downto 3) /= "00" then   -- the row's sample line A was skipped (tall steps)
                            q_la   <= '1';
                            q_arma <= '0';
                        end if;
                    elsif q_arma = '1' and p1_uy(4 downto 3) /= "00" then
                        q_la   <= '1';
                        q_arma <= '0';
                    elsif q_armb = '1' and p1_uy(4 downto 3) = "11" then
                        q_lb   <= '1';
                        q_armb <= '0';
                    end if;
                end if;
            end if;
            -- along the line (S1 coordinates)
            q_in <= '0';
            if p1_ux >= 0 and p1_ux < signed(resize(s_wl, 13)) and s_av(1) = '1' then
                q_in <= '1';
            end if;
            q_cx <= unsigned(p1_ux(10 downto 5));
            rb_ra <= unsigned(p1_ux(10 downto 5));
            if q_in = '1' and unsigned(p1_ux(10 downto 5)) /= q_cx then
                if q_la = '1' then
                    rb_we <= '1';
                    rb_wa <= q_cx;
                    rb_wd <= std_logic_vector(q_acc(10 downto 3));
                elsif q_lb = '1' then
                    rb_we <= '1';
                    rb_wa <= q_cx;
                    v_s   := resize(q_acc(10 downto 3), 9) + resize(unsigned(rb_q), 9);
                    rb_wd <= std_logic_vector(v_s(8 downto 1));
                end if;
            end if;
            -- the copy in the blanking after line B
            if s_av(1) = '0' and s_av(2) = '1' and q_lb = '1' then
                q_cpy  <= '1';
                q_ck   <= (others => '0');
                q_crow <= q_row;
            elsif q_cpy = '1' then
                rb_ra <= q_ck(5 downto 0);
                q_ck  <= q_ck + 1;
                if q_ck = 63 then
                    q_cpy <= '0';
                end if;
            end if;
            q_cv <= q_cv(1 downto 0) & q_cpy;
            if q_cv(2) = '1' then
                cam_we <= '1';
                cam_wa <= q_crow & (q_ck(5 downto 0) - 3);
                cam_wd <= rb_q;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pixel path S1 .. S12: panel lookup, local coordinates, frames, element
    -- cells, hash, element geometry
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_inl : boolean;
        variable v_ux  : unsigned(10 downto 0);
        variable v_x0, v_w : unsigned(4 downto 0);
        variable v_y0, v_h : unsigned(3 downto 0);
        variable v_lx, v_ly, v_ww, v_hh : unsigned(11 downto 0);
        variable v_ml, v_mt : unsigned(5 downto 0);
        variable v_mlr, v_mtb : unsigned(6 downto 0);
        variable v_off, v_offy : signed(13 downto 0);
        variable v_e   : unsigned(13 downto 0);
        variable v_ex  : unsigned(6 downto 0);
        variable v_ey  : unsigned(7 downto 0);
        variable v_fx, v_fy : unsigned(10 downto 0);
        variable v_nx, v_ny : unsigned(6 downto 0);
        variable v_ps  : unsigned(10 downto 0);
        variable v_ok  : boolean;
        variable v_t   : unsigned(5 downto 0);
        variable v_flx, v_fly : unsigned(11 downto 0);
        variable v_cls : unsigned(1 downto 0);
        variable v_ci  : unsigned(2 downto 0);
        variable v_fm  : unsigned(1 downto 0);
        variable v_fl  : boolean;
        variable v_kx, v_ky : unsigned(5 downto 0);
        variable v_k   : unsigned(15 downto 0);
        variable v_cxs, v_cys : unsigned(11 downto 0);
        variable v_hx  : unsigned(9 downto 0);
        variable v_rm, v_rn : signed(10 downto 0);
        variable v_q   : signed(11 downto 0);
        variable v_pb  : signed(11 downto 0);
        variable v_l   : signed(11 downto 0);
        variable v_ins : unsigned(9 downto 0);
        variable v_lx1 : signed(11 downto 0);
        variable v_lu  : unsigned(10 downto 0);
        variable v_ox, v_oy, v_pa, v_pm, v_bi, v_lb, v_lt : signed(11 downto 0);
        variable v_nl  : unsigned(11 downto 0);
        variable v_rt  : signed(10 downto 0);
        variable v_rnd : unsigned(1 downto 0);
        variable v_exm : unsigned(6 downto 0);
        variable v_bx : unsigned(4 downto 0);
        variable v_sps : unsigned(2 downto 0);
        variable v_r34 : unsigned(9 downto 0);
        variable v_crs : std_logic;
        variable v_h3  : unsigned(15 downto 0);
        variable v_ph  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- S1: layout coordinates
            p1_ux <= signed('0' & d_vx(12 downto 1)) - signed(resize(s_ox, 13));
            p1_uy <= signed('0' & c_vy(18 downto 8)) - 28;

            -- S2: inside the layout? the cell map address
            v_inl := p1_ux >= 0 and p1_ux < signed(resize(s_wl, 13)) and p1_uy >= 0 and p1_uy < 1024;
            v_ux  := unsigned(p1_ux(10 downto 0));
            if s_mir = '1' and v_ux >= s_half then   -- Mirror: the right half reads the left half's layout
                v_ux := s_wlm1 - v_ux;
                p_b(2)(12) <= '1';
            else
                p_b(2)(12) <= '0';
            end if;
            p_b(2)(11) <= f_b(v_inl);
            p_b(2)(10 downto 0) <= std_logic_vector(v_ux);
            cm_ra <= unsigned(p1_uy(9 downto 6)) & v_ux(10 downto 6);
            -- S3 .. S6: cell map -> record
            for i in 3 to 6 loop
                p_b(i) <= p_b(i - 1);
            end loop;
            rec_ra <= unsigned(cm_q(4 downto 0));   -- S4
            p6_rec <= rec_q;                        -- S6

            -- S7: the record; panel-local and inner coordinates, sizes
            v_x0 := unsigned(p6_rec(4 downto 0));
            v_y0 := unsigned(p6_rec(8 downto 5));
            v_w  := unsigned(p6_rec(13 downto 9));
            v_h  := unsigned(p6_rec(17 downto 14));
            v_ux := unsigned(p_b(6)(10 downto 0));
            v_lx := resize((v_ux(10 downto 6) - v_x0) & v_ux(5 downto 0), 12);
            v_ly := resize((unsigned(p1_uy(9 downto 6)) - v_y0) & unsigned(p1_uy(5 downto 0)), 12);
            v_ww := resize(v_w + 1, 6) & "000000";
            v_hh := resize(resize(v_h, 5) + 1, 6) & "000000";
            if p6_rec(43) = '1' and st_ft /= "000" then
                v_ml := st_ml; v_mt := st_mt; v_mlr := st_mlr; v_mtb := st_mtb;
            else
                v_ml := to_unsigned(8, 6); v_mt := to_unsigned(8, 6);
                v_mlr := to_unsigned(16, 7); v_mtb := to_unsigned(16, 7);
            end if;
            p7_lxw <= signed(resize(v_lx, 13)) - signed(resize(v_ml, 13));
            p7_lyw <= signed(resize(v_ly, 13)) - signed(resize(v_mt, 13));
            p7_win <= signed(resize(v_ww, 13)) - signed(resize(v_mlr, 13));
            p7_hin <= signed(resize(v_hh, 13)) - signed(resize(v_mtb, 13));
            p7_dr  <= v_ww - 1 - v_lx;
            p7_db  <= resize(v_hh - 1 - v_ly, 11);
            p7_lx  <= v_lx(10 downto 0);
            p7_ly  <= v_ly(9 downto 0);
            p7_w   <= v_ww;
            p7_kind <= unsigned(p6_rec(20 downto 18));
            p7_pxc  <= unsigned(p6_rec(23 downto 21));
            p7_pyc  <= unsigned(p6_rec(26 downto 24));
            p7_var  <= unsigned(p6_rec(30 downto 27));
            p7_col  <= unsigned(p6_rec(33 downto 31));
            p7_seed <= unsigned(p6_rec(41 downto 34));
            p7_or   <= p6_rec(42);
            p7_frm  <= p6_rec(43);
            p7_inl  <= p_b(6)(11);
            p7_mr   <= p_b(6)(12);
            if p_b(6)(12) = '1' then p7_ux <= s_wlm1 - v_ux; else p7_ux <= v_ux; end if;

            -- S8: element offsets, frame terms
            case p7_pxc is
                when "000"  => v_off := resize(signed('0' & p7_win(3 downto 1)), 14);
                when "001"  => v_off := resize(signed('0' & p7_win(4 downto 1)), 14);
                when "010"  => v_off := resize(signed('0' & p7_win(5 downto 1)), 14);
                when "011"  => v_off := resize(signed('0' & p7_win(6 downto 1)), 14);
                when "100"  => v_off := resize(signed('0' & p7_win(7 downto 1)), 14);
                when others => v_off := (others => '0');
            end case;
            case p7_pyc is
                when "000"  => v_offy := resize(signed('0' & p7_hin(3 downto 1)), 14);
                when "001"  => v_offy := resize(signed('0' & p7_hin(4 downto 1)), 14);
                when "010"  => v_offy := resize(signed('0' & p7_hin(5 downto 1)), 14);
                when "011"  => v_offy := resize(signed('0' & p7_hin(6 downto 1)), 14);
                when "100"  => v_offy := resize(signed('0' & p7_hin(7 downto 1)), 14);
                when others => v_offy := (others => '0');
            end case;
            p8_lxe <= resize(p7_lxw, 14) - v_off;
            p8_lye <= resize(p7_lyw, 14) - v_offy;
            if p7_dr < resize(p7_lx, 12) then p8_cx <= p7_dr(10 downto 0); else p8_cx <= p7_lx; end if;
            if p7_db < resize(p7_ly, 11) then p8_cy <= p7_db; else p8_cy <= resize(p7_ly, 11); end if;
            p8_lxw <= p7_lxw; p8_lyw <= p7_lyw; p8_win <= p7_win; p8_hin <= p7_hin;
            p8_lx <= p7_lx; p8_ly <= p7_ly; p8_dr <= p7_dr; p8_db <= p7_db; p8_w <= p7_w;
            p8_kind <= p7_kind; p8_pxc <= p7_pxc; p8_pyc <= p7_pyc; p8_col <= p7_col;
            p8_var <= p7_var; p8_seed <= p7_seed; p8_or <= p7_or; p8_frm <= p7_frm;
            p8_inl <= p7_inl; p8_ux <= p7_ux; p8_mr <= p7_mr;

            -- S9: element cell; frame result
            v_e := unsigned(p8_lxe);
            case p8_pxc is
                when "000"  => v_ex := v_e(10 downto 4); v_fx := resize(v_e(3 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(10 downto 4)), 7); v_ps := to_unsigned(16, 11);
                when "001"  => v_ex := v_e(11 downto 5); v_fx := resize(v_e(4 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 5)), 7); v_ps := to_unsigned(32, 11);
                when "010"  => v_ex := v_e(12 downto 6); v_fx := resize(v_e(5 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 6)), 7); v_ps := to_unsigned(64, 11);
                when "011"  => v_ex := resize(v_e(12 downto 7), 7); v_fx := resize(v_e(6 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 7)), 7); v_ps := to_unsigned(128, 11);
                when "100"  => v_ex := resize(v_e(12 downto 8), 7); v_fx := resize(v_e(7 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 8)), 7); v_ps := to_unsigned(256, 11);
                when others => v_ex := (others => '0'); v_fx := v_e(10 downto 0);
                               if p8_win > 0 then v_nx := to_unsigned(1, 7); else v_nx := (others => '0'); end if;
                               v_ps := unsigned(p8_win(10 downto 0));
            end case;
            p9_ex <= v_ex; p9_fx <= v_fx; p9_nx <= v_nx; p9_pxs <= v_ps;
            v_ok := p8_lxe >= 0 and v_ex < v_nx;
            v_e := unsigned(p8_lye);
            case p8_pyc is
                when "000"  => v_ey := v_e(11 downto 4); v_fy := resize(v_e(3 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(10 downto 4)), 7); v_ps := to_unsigned(16, 11);
                when "001"  => v_ey := v_e(12 downto 5); v_fy := resize(v_e(4 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 5)), 7); v_ps := to_unsigned(32, 11);
                when "010"  => v_ey := v_e(13 downto 6); v_fy := resize(v_e(5 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 6)), 7); v_ps := to_unsigned(64, 11);
                when "011"  => v_ey := resize(v_e(13 downto 7), 8); v_fy := resize(v_e(6 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 7)), 7); v_ps := to_unsigned(128, 11);
                when "100"  => v_ey := resize(v_e(13 downto 8), 8); v_fy := resize(v_e(7 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 8)), 7); v_ps := to_unsigned(256, 11);
                when others => v_ey := (others => '0'); v_fy := v_e(10 downto 0);
                               if p8_hin > 0 then v_ny := to_unsigned(1, 7); else v_ny := (others => '0'); end if;
                               v_ps := unsigned(p8_hin(10 downto 0));
            end case;
            p9_ey <= v_ey; p9_fy <= v_fy; p9_pys <= v_ps;
            v_ok := v_ok and p8_lye >= 0 and resize(v_ey, 8) < resize(v_ny, 8);
            p9_val <= f_b(v_ok);
            p9_inr <= f_b(p8_lxw >= 0 and p8_lxw < p8_win and p8_lyw >= 0 and p8_lyw < p8_hin);
            -- frame corners drawn by coverage: the elbow's outer corner (radius 28 about (32, 32)), its
            -- fillet (the bar outside radius 10 about (54, 34)), the bezel's corners (radius 16 about
            -- (20, 20) in folded coordinates); none of them reaches an element
            v_fm := "00";
            v_fl := p8_lx >= 44 and p8_lx < 54 and p8_ly >= 24 and p8_ly < 34 and not (p8_lx >= 52 and p8_ly >= 32);
            if p8_frm = '1' and st_ft = "001" then
                if p8_lx < 32 and p8_ly < 32 then v_fm := "01"; elsif v_fl then v_fm := "10"; end if;
            elsif p8_frm = '1' and st_ft = "100" then
                if p8_cx < 20 and p8_cy < 20 and (p8_cx < 12 or p8_cy < 12) then v_fm := "11"; end if;
            end if;
            p9_fm <= v_fm;
            if st_ft = "100" then   -- the coordinates the offsets come from (at S10)
                p9_fqx <= p8_cx(5 downto 0); p9_fqy <= p8_cy(5 downto 0);
            else
                p9_fqx <= p8_lx(5 downto 0); p9_fqy <= p8_ly(5 downto 0);
            end if;
            -- frame
            v_flx := resize(p8_lx, 12);
            v_fly := resize(p8_ly, 12);
            v_cls := "00";
            if p8_var(3) = '1' then v_ci := p8_col; else v_ci := "000"; end if;
            v_t := resize(st_t, 6);
            if p8_frm = '1' then
                case st_ft is
                    when "001" =>   -- elbow: top bar, left bar, round outer corner, inner fillet, the box at the bar's end
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 or (p8_lx < 44 and not (p8_ly >= 64 and p8_ly(5 downto 0) < 4)) or v_fl then
                                v_cls := "01";
                            end if;
                        end if;
                    when "010" | "011" | "110" =>   -- box, brackets, chamfer
                        if p8_cx >= 4 and p8_ly >= 12 and p8_db >= 4 then
                            v_flx := resize(p8_cx, 12) - 4;
                            if p8_ly < resize(p8_db, 10) + 8 then
                                v_fly := resize(p8_ly, 12) - 12;
                            else
                                v_fly := resize(p8_db, 12) - 4;
                            end if;
                            if st_ft = "010" then
                                if v_flx < v_t or v_fly < v_t then v_cls := "10"; end if;
                            elsif st_ft = "011" then
                                if (v_flx < v_t and v_fly < 24) or (v_fly < v_t and v_flx < 24) then v_cls := "10"; end if;
                            else
                                if v_flx + v_fly >= 16 then
                                    if v_flx < v_t or v_fly < v_t or v_flx + v_fly < 16 + v_t + resize(v_t(3 downto 1), 12) then
                                        v_cls := "10";
                                    end if;
                                end if;
                            end if;
                        end if;
                    when "100" =>   -- bezel: a filled rounded panel (corners radius 16, by coverage)
                        if (p8_cx >= 4 and p8_cy >= 4) or v_fm = "11" then
                            v_cls := "11";
                        end if;
                    when "101" =>   -- header bar over a box
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 then
                                v_cls := "01";
                            elsif p8_cx < 4 + v_t or p8_db < 4 + v_t then
                                v_cls := "10";
                            end if;
                        end if;
                    when "111" =>   -- hazard bar over a heavy box
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 then
                                if (p8_lx(4) xor p8_ly(4)) = '1' then
                                    v_cls := "01"; v_ci := "011";
                                end if;
                            elsif p8_cx < 4 + shift_left(v_t, 1) or p8_db < 4 + shift_left(v_t, 1) then
                                v_cls := "10";
                            end if;
                        end if;
                    when others =>
                        null;
                end case;
            end if;
            p9_frc <= v_cls; p9_frci <= v_ci;
            -- background dots every 32 units
            p9_bgd <= f_b(p8_ux(4 downto 1) = "0000" and p1_uy(4 downto 1) = "0000");
            p9_kind <= p8_kind; p9_pxc <= p8_pxc; p9_col <= p8_col; p9_var <= p8_var; p9_seed <= p8_seed;
            p9_or <= p8_or; p9_inl <= p8_inl; p9_ux <= p8_ux; p9_mr <= p8_mr;

            -- S10: element halves, folds, body halves and corner radius; hash round 1; camera address
            v_hx := p9_pxs(10 downto 1);
            if p9_fx < resize(v_hx, 11) then
                p10_ax <= v_hx - 1 - p9_fx(9 downto 0); p10_sxn <= not p9_mr;
            else
                p10_ax <= p9_fx(9 downto 0) - v_hx; p10_sxn <= p9_mr;
            end if;
            v_rm := signed(resize(v_hx, 11)) - signed(resize(st_g2, 11));
            p10_hbx <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g2, 12));
            v_hx := p9_pys(10 downto 1);
            if p9_fy < resize(v_hx, 11) then
                p10_ay <= v_hx - 1 - p9_fy(9 downto 0); p10_syn <= '1';
            else
                p10_ay <= p9_fy(9 downto 0) - v_hx; p10_syn <= '0';
            end if;
            v_rn := signed(resize(v_hx, 11)) - signed(resize(st_g2, 11));
            p10_hby1  <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g21, 12));
            p10_hby20 <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g220, 12));
            p10_bhx <= v_rm;
            p10_bhy <= v_rn;
            if v_rm < v_rn then v_q := resize(v_rm, 12); else v_q := resize(v_rn, 12); end if;
            if v_q < 0 then v_q := (others => '0'); end if;
            -- a scope is a circle; a trace a screen with rounded corners (a quarter, or square)
            if p9_kind = K_POL then
                v_rnd := "11";
            elsif p9_kind = K_TRC and st_rnd /= "00" then
                v_rnd := "01";
            else
                v_rnd := st_rnd;
            end if;
            case v_rnd is
                when "00"   => p10_rr <= (others => '0');
                when "01"   => p10_rr <= unsigned(v_q(11 downto 2));
                when "10"   => p10_rr <= unsigned(v_q(10 downto 1));
                when others => p10_rr <= unsigned(v_q(9 downto 0));
            end case;
            p10_fx <= p9_fx; p10_fy <= p9_fy;
            -- the element's column, counted from the other end when mirrored (the same hash each side)
            if p9_mr = '1' then v_exm := p9_nx - 1 - p9_ex; else v_exm := p9_ex; end if;
            -- a trace's grid (32 units)
            p10_grid  <= f_b(p9_fx(4 downto 0) = "00000" or p9_fy(4 downto 0) = "00000");
            -- hash key: element (column, row), or a scope's or trace's panel alone
            if p9_kind = K_POL or p9_kind = K_TRC then
                v_k := (others => '0');
            else
                v_k := ("000" & p9_ey(5 downto 0) & v_exm);
            end if;
            v_k := v_k xor (p9_seed & x"00") xor (x"00" & p9_seed);
            p10_h <= f_h1(v_k);
            -- the camera at the element's centre
            -- (a scope: under the pixel, for its blips; a trace: its column, at the panel's middle row)
            if p9_kind = K_POL or p9_kind = K_TRC then
                v_cxs := resize(p9_ux, 12);
            elsif p9_mr = '1' then
                v_cxs := resize(p9_ux, 12) + resize(p9_fx, 12) - resize(p9_pxs(10 downto 1), 12);
            else
                v_cxs := resize(p9_ux, 12) + resize(p9_pxs(10 downto 1), 12) - resize(p9_fx, 12);
            end if;
            if p9_kind = K_POL then
                v_cys := resize(unsigned(p1_uy(9 downto 0)), 12);
            else
                v_cys := resize(unsigned(p1_uy(9 downto 0)), 12) + resize(p9_pys(10 downto 1), 12) - resize(p9_fy, 12);
            end if;
            cam_ra <= v_cys(9 downto 5) & v_cxs(10 downto 5);
            -- the blip's disc inside its camera cell (octagonal distance < 11 from the cell's centre)
            -- (the disc's width on each of the cell's 32 rows, against the pixel's distance across)
            v_bx := '0' & (p9_ux(3 downto 0) xor (3 downto 0 => not p9_ux(4)));
            p10_blipd <= f_b(v_bx < C_BLIPW(to_integer(unsigned(p1_uy(4 downto 0)))));
            p10_val <= p9_val; p10_inr <= p9_inr; p10_inl <= p9_inl; p10_or <= p9_or;
            p10_fm <= p9_fm;
            case p9_fm is   -- the frame corner's centre; its offsets from it
                when "01"   => v_kx := to_unsigned(32, 6); v_ky := to_unsigned(32, 6);
                when "10"   => v_kx := to_unsigned(54, 6); v_ky := to_unsigned(34, 6);
                when others => v_kx := to_unsigned(20, 6); v_ky := to_unsigned(20, 6);
            end case;
            p10_fqx <= v_kx - p9_fqx; p10_fqy <= v_ky - p9_fqy;
            p10_kind <= p9_kind; p10_pxc <= p9_pxc; p10_col <= p9_col; p10_var <= p9_var; p10_seed <= p9_seed;
            p10_frc <= p9_frc; p10_frci <= p9_frci; p10_bgd <= p9_bgd;

            -- S11: corner offsets (a scope: its centre's), edge flags, bar position, the scope's terms; hash round 2
            v_ox := signed(resize(p10_ax, 12)) - resize(p10_bhx, 12);   -- < 0 inside the body
            v_oy := signed(resize(p10_ay, 12)) - resize(p10_bhy, 12);
            if p10_fm = "00" and p10_kind = K_POL then
                p11_qx <= p10_ax; p11_qy <= p10_ay;
                p11_rr <= p10_rr - 1;
            elsif p10_fm = "00" then
                v_q := v_ox + signed(resize(p10_rr, 12));
                if v_q < 0 then p11_qx <= (others => '0');
                elsif v_q > 1023 then p11_qx <= (others => '1');
                else p11_qx <= unsigned(v_q(9 downto 0)); end if;
                v_q := v_oy + signed(resize(p10_rr, 12));
                if v_q < 0 then p11_qy <= (others => '0');
                elsif v_q > 1023 then p11_qy <= (others => '1');
                else p11_qy <= unsigned(v_q(9 downto 0)); end if;
                p11_rr <= p10_rr - 1;
            else
                p11_qx <= resize(p10_fqx, 10); p11_qy <= resize(p10_fqy, 10);
                case p10_fm is
                    when "01"   => p11_rr <= to_unsigned(27, 10);
                    when "10"   => p11_rr <= to_unsigned(9, 10);
                    when others => p11_rr <= to_unsigned(15, 10);
                end case;
            end if;
            p11_fm <= p10_fm;
            p11_sq <= f_b(p10_rr = 0);
            p11_oxb <= not v_ox(11);
            p11_oyb <= not v_oy(11);
            p11_ext <= f_b(v_ox + signed(resize(st_t, 12)) >= 0);
            p11_eyt <= f_b(v_oy + signed(resize(st_t, 12)) >= 0);
            p11_rsq <= f_b(p10_rr(9 downto 4) = "000000" and p10_rr(3 downto 0) <= st_t);
            if p10_or = '0' then
                p11_acen <= f_b(p10_ax < 2);
                v_pa := p10_hby1;                           -- hp + bh - 1 - f, from the bottom
                v_pm := signed(resize(p10_fy, 12));
                v_l  := shift_left(resize(p10_bhy, 12), 1);
            else
                p11_acen <= f_b(p10_ay < 2);
                v_pa := signed(resize(p10_fx, 12));          -- f - hp + bh = f - g2, from the left
                v_pm := signed(resize(st_g2, 12));
                v_l  := shift_left(resize(p10_bhx, 12), 1);
            end if;
            v_pb := v_pa - v_pm;
            if v_pb < 0 then p11_posb <= (others => '0'); else p11_posb <= unsigned(v_pb(10 downto 0)); end if;
            if v_l < 0 then v_lu := (others => '0'); else v_lu := unsigned(v_l(10 downto 0)); end if;
            p11_len  <= v_lu;
            p11_seg  <= f_b(v_pb(3 downto 2) /= "11");
            p11_warn <= f_b(v_pb >= signed('0' & (v_lu - shift_right(v_lu, 2))));
            -- a scope: its pie (a slow swing of its own), ring pitch by radius, crosshair, blip disc,
            -- carried in the bar position's place
            if p10_kind = K_POL then
                if p10_rr >= 512 then v_sps := "111";
                elsif p10_rr >= 256 then v_sps := "110";
                elsif p10_rr >= 128 then v_sps := "101";
                elsif p10_rr >= 64 then v_sps := "100";
                else v_sps := "011"; end if;
                v_r34 := p10_rr - shift_right(p10_rr, 2);
                v_crs := f_b(p10_ax < st_t(3 downto 1) or p10_ay < st_t(3 downto 1));
                p11_posb <= v_r34(9 downto 4) & p10_blipd & v_crs & v_sps;
                p11_seg <= v_r34(3); p11_warn <= v_r34(2); p11_acen <= v_r34(1); p11_r34 <= v_r34(0);
            end if;
            if p10_kind = K_TRC then
                p11_seg <= f_b(p10_fx(4 downto 0) >= 3 and p10_fx(4 downto 0) < 29);
            end if;
            p11_pie <= f_tri(s_a(12 downto 4) + (p10_seed & '0'));
            p11_grid <= p10_grid;
            p11_sxn <= p10_sxn; p11_syn <= p10_syn;
            p11_fx  <= p10_fx(9 downto 0);
            p11_h <= f_h2(p10_h);
            p11_cm <= s_lpar & p10_bgd & "00" & std_logic_vector(p10_frci)   -- (bits 8 .. 7 unused)
                      & std_logic_vector(p10_frc) & p10_inr & p10_inl;

            -- S12: hash round 3; what the values path takes from here
            v_h3 := f_h3(p11_h);
            if pd_kind(11) = K_TRC then   -- a trace's "hash" is its phase along the line (stepped: a 32-unit column)
                if (pd_var(11)(1) xor s_gx) = '1' then v_ph := p11_fx(9 downto 5) & "0000"; else v_ph := p11_fx(9 downto 1); end if;
                p12_h <= v_h3(15 downto 9) & (v_ph + (pd_seed(11) & '0'));
            else
                p12_h <= v_h3;
            end if;
            p12_len  <= p11_len(10 downto 2);
        end if;
    end process;

    -- scalars carried S11 .. S12
    p_dly : process(clk)
    begin
        if rising_edge(clk) then
            pd_kind(11) <= p10_kind; pd_col(11) <= p10_col; pd_var(11) <= p10_var; pd_seed(11) <= p10_seed;
            pd_val(11)  <= p10_val;
            pd_kind(12) <= pd_kind(11); pd_col(12) <= pd_col(11); pd_var(12) <= pd_var(11);
            pd_seed(12) <= pd_seed(11); pd_val(12) <= pd_val(11);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The context ring: S11's word written, read back at S19, into fabric at S20
    --   [10:0] inl inr frc frci frl frn bgd lp  [13:11] kind  [16:14] colour
    --   [20:17] variant  [21] element valid  [25:22] oxb oyb ext eyt  [35:26] radius - 1
    --   [36] radius 0  [46] radius <= t  [57:47] bar position  [58] segment  [59] warn
    --   [60] slider track  [62:61] frame corner
    ---------------------------------------------------------------------------
    p_ctx : process(all)
        variable v : std_logic_vector(63 downto 0);
    begin
        v := (others => '0');
        v(10 downto 0)  := p11_cm;
        v(13 downto 11) := std_logic_vector(pd_kind(11));
        v(16 downto 14) := std_logic_vector(pd_col(11));
        v(20 downto 17) := std_logic_vector(pd_var(11));
        v(21) := pd_val(11);
        v(22) := p11_oxb; v(23) := p11_oyb; v(24) := p11_ext; v(25) := p11_eyt;
        v(35 downto 26) := std_logic_vector(p11_rr);
        v(36) := p11_sq;
        v(44 downto 37) := std_logic_vector(p11_pie);
        v(45) := p11_grid;
        v(46) := p11_rsq;
        v(62 downto 61) := std_logic_vector(p11_fm);
        v(63) := p11_r34;
        v(57 downto 47) := std_logic_vector(p11_posb);
        v(58) := p11_seg; v(59) := p11_warn; v(60) := p11_acen;
        ctx_in <= v;
    end process;

    ---------------------------------------------------------------------------
    -- CORDIC S12 .. S22: radius (1/8 units) and angle of the corner (or scope) offsets: rounded bodies,
    -- pills, circles, frame corners and every scope
    ---------------------------------------------------------------------------
    p_cor : process(clk)
        -- atan(2^-i) in 1/4096 turn: 302, 160, 81, 41, 20, 10, 5, 3
        variable v_d  : std_logic;
        variable v_ys : signed(13 downto 0);
        variable v_x  : unsigned(14 downto 0);
        variable v_y1 : unsigned(15 downto 0);
        variable v_y2 : unsigned(15 downto 0);
        variable v_y3 : unsigned(14 downto 0);
        variable v_y4 : unsigned(13 downto 0);
        variable v_y5 : unsigned(12 downto 0);
        variable v_y6 : unsigned(11 downto 0);
        variable v_y7 : unsigned(10 downto 0);
        variable v_r  : unsigned(13 downto 0);
        variable v_p, v_q : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- S12: folded into the first octant (x >= y >= 0), in 1/8 units
            if p11_qy > p11_qx then
                k0_x <= resize(p11_qy & "000", 14); k0_y <= signed(resize(p11_qx & "000", 15)); c_sw(12) <= '1';
            else
                k0_x <= resize(p11_qx & "000", 14); k0_y <= signed(resize(p11_qy & "000", 15)); c_sw(12) <= '0';
            end if;
            c_sx(12) <= p11_sxn;
            c_sy(12) <= p11_syn;
            -- S13 .. S20: eight rotations toward y = 0, each one adder of a conditionally inverted operand
            -- (x + (y >> i xor m) + m, the + m as a carry in at an extra low bit); y narrows as it shrinks
            -- rotation 1
            v_d := not k0_y(14);   -- y >= 0
            v_ys := resize(shift_right(k0_y, 1), 14);
            v_x := (k0_x & '1') + (unsigned(std_logic_vector(v_ys) xor (13 downto 0 => not v_d)) & not v_d);
            k1_x <= v_x(14 downto 1);
            v_y1 := unsigned(k0_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k0_x, 1), 15)) xor (14 downto 0 => v_d)) & v_d);
            k1_y <= signed(v_y1(15 downto 1));
            k1_d <= (0 => v_d);
            -- rotation 2
            v_d := not k1_y(14);   -- y >= 0
            v_ys := resize(shift_right(k1_y, 2), 14);
            v_x := (k1_x & '1') + (unsigned(std_logic_vector(v_ys) xor (13 downto 0 => not v_d)) & not v_d);
            k2_x <= v_x(14 downto 1);
            v_y2 := unsigned(k1_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k1_x, 2), 15)) xor (14 downto 0 => v_d)) & v_d);
            k2_y <= signed(v_y2(14 downto 1));
            k2_d <= k1_d & v_d;
            -- rotation 3
            v_d := not k2_y(13);   -- y >= 0
            v_ys := resize(shift_right(k2_y, 3), 14);
            v_x := (k2_x & '1') + (unsigned(std_logic_vector(v_ys) xor (13 downto 0 => not v_d)) & not v_d);
            k3_x <= v_x(14 downto 1);
            v_y3 := unsigned(k2_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k2_x, 3), 14)) xor (13 downto 0 => v_d)) & v_d);
            k3_y <= signed(v_y3(13 downto 1));
            k3_d <= k2_d & v_d;
            -- rotation 4
            v_d := not k3_y(12);   -- y >= 0
            v_ys := resize(shift_right(k3_y, 4), 14);
            v_x := (k3_x & '1') + (unsigned(std_logic_vector(v_ys) xor (13 downto 0 => not v_d)) & not v_d);
            k4_x <= v_x(14 downto 1);
            v_y4 := unsigned(k3_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k3_x, 4), 13)) xor (12 downto 0 => v_d)) & v_d);
            k4_y <= signed(v_y4(12 downto 1));
            k4_d <= k3_d & v_d;
            -- rotation 5
            v_d := not k4_y(11);   -- y >= 0
            v_ys := resize(shift_right(k4_y, 5), 14);
            v_x := (k4_x & '1') + (unsigned(std_logic_vector(v_ys) xor (13 downto 0 => not v_d)) & not v_d);
            k5_x <= v_x(14 downto 1);
            v_y5 := unsigned(k4_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k4_x, 5), 12)) xor (11 downto 0 => v_d)) & v_d);
            k5_y <= signed(v_y5(11 downto 1));
            k5_d <= k4_d & v_d;
            -- rotation 6
            v_d := not k5_y(10);   -- y >= 0
            k6_x <= k5_x;
            v_y6 := unsigned(k5_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k5_x, 6), 11)) xor (10 downto 0 => v_d)) & v_d);
            k6_y <= signed(v_y6(10 downto 1));
            k6_d <= k5_d & v_d;
            -- rotation 7
            v_d := not k6_y(9);   -- y >= 0
            k7_x <= k6_x;
            v_y7 := unsigned(k6_y & '1') + (unsigned(std_logic_vector(resize(shift_right(k6_x, 7), 10)) xor (9 downto 0 => v_d)) & v_d);
            k7_y <= signed(v_y7(9 downto 1));
            k7_d <= k6_d & v_d;
            -- rotation 8
            v_d := not k7_y(8);   -- y >= 0
            k8_x <= k7_x;
            c20_q <= std_logic_vector(to_unsigned(C_ATAN(to_integer(unsigned(k7_d & v_d))), 8));   -- block RAM
            for i in 13 to 21 loop
                c_sw(i) <= c_sw(i - 1); c_sx(i) <= c_sx(i - 1); c_sy(i) <= c_sy(i - 1);
            end loop;
            -- S21: the gain (1 / 1.1642 ~ 1 - 1/8 - 1/64) in two parts; the octant's angle from the table
            c21_t1 <= k8_x - shift_right(k8_x, 3);
            c21_t2 <= shift_right(k8_x, 6);
            c21_t <= unsigned(c20_q);
            -- S22: the radius (held to 13 bits); the angle unfolded (0 = +x, clockwise on the screen)
            v_r := c21_t1 - c21_t2;
            if v_r(13) = '1' then c22_r <= (others => '1'); else c22_r <= v_r(12 downto 0); end if;
            if c_sw(21) = '1' then
                v_p := to_unsigned(256, 10) - resize(c21_t, 10);
            else
                v_p := resize(c21_t, 10);
            end if;
            if c_sx(21) = '0' and c_sy(21) = '0' then
                v_q := v_p;
            elsif c_sx(21) = '1' and c_sy(21) = '0' then
                v_q := to_unsigned(512, 10) - v_p;
            elsif c_sx(21) = '1' and c_sy(21) = '1' then
                v_q := to_unsigned(512, 10) + v_p;
            else
                v_q := to_unsigned(0, 10) - v_p;
            end if;
            c22_t <= v_q;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Values S12 .. S20: two triangle LFOs an element, mixed toward the camera
    -- by Camera, plus P12's offset, clamped; times a length (meters); lit
    -- against the element's threshold; blink
    ---------------------------------------------------------------------------
    p_val : process(clk)
        variable v_s  : unsigned(8 downto 0);
        variable v_m  : signed(11 downto 0);
        variable v_b  : natural range 0 to 19;
        variable v_lt : unsigned(16 downto 0);
        variable v_kk : unsigned(4 downto 0);
        variable v_g0, v_g1, v_g2, v_g3 : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- S12: the camera, out of block RAM into fabric
            v12_cam <= unsigned(cam_q);
            -- S13: the phases, the threshold, blink, the length
            if pd_kind(12) = K_TRC then   -- a trace: two waves running along its line
                v13_pa <= s_a(11 downto 3) + p12_h(8 downto 0);
                v13_pb <= s_a(9 downto 1) + (p12_h(7 downto 0) & '0');
            else
                v13_pa <= s_a(12 downto 4) + p12_h(8 downto 0);
                if p12_h(9) = '1' then
                    v13_pb <= s_a(10 downto 2) + p12_h(15 downto 7);
                else
                    v13_pb <= s_a(11 downto 3) + p12_h(15 downto 7);
                end if;
            end if;
            -- a scope reads the camera alone, against a fixed threshold: its blips
            if pd_kind(12) = K_POL then v13_thr <= to_unsigned(150, 8); else v13_thr <= p12_h(15 downto 8); end if;
            v13_pol <= f_b(pd_kind(12) = K_POL);
            v_b := 6 + to_integer(p12_h(13 downto 12));
            v13_blk <= f_b(resize(p12_h(11 downto 9), 4) < st_blk and s_a(v_b) = '1');
            v13_cam <= v12_cam;
            vd_len(13) <= p12_len;
            for i in 14 to 18 loop
                vd_len(i) <= vd_len(i - 1);
            end loop;
            -- S14: the LFO value
            v_s := resize(f_tri(v13_pa), 9) + resize(f_tri(v13_pb), 9);
            if v13_pol = '1' then v14_vi <= (others => '0'); else v14_vi <= v_s(8 downto 1); end if;
            v14_cam <= v13_cam; v14_thr <= v13_thr; v14_blk <= v13_blk;
            -- S15
            v15_d  <= signed(resize(v14_cam, 10)) - signed(resize(v14_vi, 10));
            v15_vi <= v14_vi; v15_thr <= v14_thr; v15_blk <= v14_blk;
            -- S16
            -- d x K6 / 2 (0 .. 16) as gated shift-adds; the value and its small ripple
            v_kk := s_k6(5 downto 1);
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if v_kk(0) = '1' then v_g0 := resize(v15_d, 14); end if;
            if v_kk(1) = '1' then v_g1 := shift_left(resize(v15_d, 14), 1); end if;
            if v_kk(2) = '1' then v_g2 := shift_left(resize(v15_d, 14), 2); end if;
            if v_kk(3) = '1' then v_g3 := shift_left(resize(v15_d, 14), 3); end if;
            v16_p0 <= v_g0 + v_g1;
            if v_kk(4) = '1' then
                v16_p1 <= shift_left(resize(v15_d, 14), 4);
            else
                v16_p1 <= v_g2 + v_g3;
            end if;
            v16_q  <= signed(resize(v15_vi, 11)) + signed(resize(v15_vi(7 downto 4), 11)) - 8;
            v16_vi <= v15_vi; v16_thr <= v15_thr; v16_blk <= v15_blk;
            -- S17: the mix, and a small ripple so a full camera still lives
            v_m := resize(v16_q, 12) + resize(shift_right(v16_p0 + v16_p1, 4), 12);
            v17_m <= v_m(10 downto 0);
            v17_thr <= v16_thr; v17_blk <= v16_blk;
            -- S18: P12
            v_m := resize(v17_m, 12) + resize(s_off, 12);
            if v_m < 0 then
                v18_lev <= (others => '0');
            elsif v_m > 255 then
                v18_lev <= (others => '1');
            else
                v18_lev <= unsigned(v_m(7 downto 0));
            end if;
            v18_thr <= v17_thr; v18_blk <= v17_blk;
            -- S19: x length in two partial products; lit
            v19_ml  <= v18_lev(3 downto 0) * vd_len(18);
            v19_mh  <= v18_lev(7 downto 4) * vd_len(18);
            v19_lit <= f_b(v18_lev > v18_thr and v18_blk = '0');
            -- S20
            v_lt := shift_left(resize(v19_mh, 17), 4) + resize(v19_ml, 17);
            v20_ll  <= v_lt(16 downto 6);
            v20_lit <= v19_lit;
            -- S21: a trace joins this pixel to the last
            v21_ll <= v20_ll;
            if v20_ll < v21_ll then
                v21_lo <= v20_ll; v21_hi <= v21_ll;
            else
                v21_lo <= v21_ll; v21_hi <= v20_ll;
            end if;
            v21_lit <= v20_lit;
            -- S22: its stroke, t / 2 + 1 each side
            v22_lo <= signed(resize(v21_lo, 13)) - signed(resize(st_t(3 downto 1), 13)) - 1;
            v22_hi <= signed(resize(v21_hi, 13)) + signed(resize(st_t(3 downto 1), 13)) + 1;
            v22_ll <= v21_ll; v22_lit <= v21_lit;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S20 / S21: the ring's word into fabric; the signed edge distances, the bar tests
    ---------------------------------------------------------------------------
    p_cls : process(clk)
        variable c    : std_logic_vector(63 downto 0);
        variable v_t  : unsigned(10 downto 0);
        variable v_pb : unsigned(10 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_d8 : signed(7 downto 0);
        variable v_w  : signed(9 downto 0);
        variable v_e  : signed(15 downto 0);
        variable v_r, v_r1, v_a : unsigned(9 downto 0);
        variable v_be, v_bi : unsigned(5 downto 0);
        variable v_b  : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            f20_c <= ctx_q;
            c   := f20_c;
            v_t := resize(st_t, 11);
            -- the signed distance (1/8 units) to the body's edge and to its inside's edge, half a unit
            -- in from the pixel centres, held to +-16 units; a square body (radius 0) and a square inside
            -- (radius <= stroke) are tested directly
            -- distance - radius + 1/2 = distance - ((radius - 1) x 8 + 4); the inside's edge is t further in
            v_e := signed(resize(c22_r, 16)) - signed(resize(unsigned(c(35 downto 26)) & "100", 16));
            if v_e > 127 then f21_sdo <= to_signed(127, 8);
            elsif v_e < -128 then f21_sdo <= to_signed(-128, 8);
            else f21_sdo <= v_e(7 downto 0); end if;
            v_w := resize(v_e(8 downto 0), 10) + signed(resize(st_t & "000", 10));
            if v_e(15) = '0' and v_e(14 downto 8) /= "0000000" then f21_sdi <= to_signed(127, 8);   -- over 255
            elsif v_e(15) = '1' and v_e(14 downto 8) /= "1111111" then f21_sdi <= to_signed(-128, 8); -- under -256
            elsif v_w > 127 then f21_sdi <= to_signed(127, 8);
            elsif v_w < -128 then f21_sdi <= to_signed(-128, 8);
            else f21_sdi <= v_w(7 downto 0); end if;
            f21_val <= c(21);
            f21_sq  <= c(36);
            f21_fm  <= unsigned(c(62 downto 61));
            f21_bin <= not c(22) and not c(23);
            f21_rsq <= c(46);
            f21_iin <= not c(24) and not c(25);
            -- the bar's fill and cap
            v_pb := unsigned(c(57 downto 47));
            v_d  := signed(resize(v_pb, 13)) - signed(resize(v22_ll, 13));
            f21_fill <= v_d(12);
            v_d8 := resize(v_d(6 downto 0), 8) + signed(resize(st_cw, 8));
            f21_cap <= f_b((v_d(12 downto 6) = "0000000" or v_d(12 downto 6) = "1111111") and
                           unsigned(v_d8) < resize(st_cw & '0', 8));
            f21_seg <= c(58); f21_warn <= c(59); f21_acen <= c(60);
            f21_lit <= v22_lit;
            -- a trace: on its stroke; its grid
            f21_tl   <= f_b(signed(resize(v_pb, 13)) >= v22_lo and signed(resize(v_pb, 13)) <= v22_hi);
            f21_grid <= c(45);
            -- a scope (radius r, angle a; its own radius r0 = stored + 1): the centre, the clock hands,
            -- the sweep and its trail, the pie, the rings' bands, ticks, dots, dashes, blips, crosshair
            v_r  := c22_r(12 downto 3);
            v_r1 := unsigned(c(35 downto 26));   -- r0 - 1
            f21_ctr <= f_b(v_r < shift_left(resize(st_t, 10), 1));
            -- hands: hour to half the radius, minute to the stored three quarters, second to the rim
            v_a := c22_t + b_h;
            f21_hh <= f_b(v_a < 16 and v_r < shift_right(v_r1, 1));
            v_a := c22_t + b_m;
            f21_hm <= f_b(v_a < 10 and v_r < unsigned(c(57 downto 52) & c(58) & c(59) & c(60) & c(63)));
            v_a := c22_t + b_s;
            f21_hs <= f_b(v_a < 6 and v_r < v_r1);
            v_a := s_a(11 downto 2) - c22_t;
            f21_swl <= f_b(v_a < 6); f21_sw1 <= f_b(v_a < 48); f21_sw2 <= f_b(v_a < 160);
            f21_pie <= f_b(c22_t(9 downto 2) < unsigned(c(44 downto 37)));
            f21_r34 <= f_b(v_r < v_r1 - shift_right(v_r1, 2));
            v_a := c22_t + s_a(10 downto 1);
            f21_dash <= v_a(5);
            f21_tick <= f_b(c22_t(4 downto 1) = "0000");
            f21_dot  <= f_b(c22_t(4 downto 2) = "000");
            -- the rings' bands (pitch 8 .. 128 by the scope's size): the band, the distance e to its
            -- nearer edge and the distance ei to its middle
            case c(49 downto 47) is
                when "011"  => v_b := v_r(4 downto 3);
                               if v_r(2) = '0' then v_be := resize(v_r(1 downto 0), 6); else v_be := resize(not v_r(1 downto 0), 6); end if;
                               v_bi := resize(not v_be(1 downto 0), 6);
                when "100"  => v_b := v_r(5 downto 4);
                               if v_r(3) = '0' then v_be := resize(v_r(2 downto 0), 6); else v_be := resize(not v_r(2 downto 0), 6); end if;
                               v_bi := resize(not v_be(2 downto 0), 6);
                when "101"  => v_b := v_r(6 downto 5);
                               if v_r(4) = '0' then v_be := resize(v_r(3 downto 0), 6); else v_be := resize(not v_r(3 downto 0), 6); end if;
                               v_bi := resize(not v_be(3 downto 0), 6);
                when "110"  => v_b := v_r(7 downto 6);
                               if v_r(5) = '0' then v_be := resize(v_r(4 downto 0), 6); else v_be := resize(not v_r(4 downto 0), 6); end if;
                               v_bi := resize(not v_be(4 downto 0), 6);
                when others => v_b := v_r(8 downto 7);
                               if v_r(6) = '0' then v_be := v_r(5 downto 0); else v_be := not v_r(5 downto 0); end if;
                               v_bi := not v_be;
            end case;
            f21_thin  <= f_b(resize(v_be, 7) < resize(st_th, 7));              -- a ring on the edge
            f21_dbl   <= f_b(resize(v_be, 7) >= resize(st_t, 7) and resize(v_be, 7) < resize(st_t2, 7));   -- a ring each side
            f21_tickz <= f_b(resize(v_be, 7) < resize(st_t2, 7));              -- ticks across the edge
            f21_dotz  <= f_b(resize(v_bi, 7) < resize(st_th, 7));             -- dots in the middle
            f21_rs    <= C_RS(to_integer(st_rs & v_b));
            f21_blip  <= c(51) and v22_lit;
            f21_cross <= c(50);
            f21_cm   <= c(10 downto 0);
            f21_kind <= unsigned(c(13 downto 11));
            f21_col  <= unsigned(c(16 downto 14));
            f21_var  <= unsigned(c(20 downto 17));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S22: each kind's picture on its body, inside and ring (colour index, level: 3 full, 2 half,
    -- 1 quarter); the outer and inner edge coverage
    ---------------------------------------------------------------------------
    p_kind : process(clk)
        -- one element's colour (on, index, level) for a pixel on its body, inside or not
        function f_wid(k : unsigned(2 downto 0); inner, fill, cap, seg, warn, acen, lit : std_logic;
                       col : unsigned(2 downto 0); var : unsigned(3 downto 0); fl : unsigned(1 downto 0))
                       return unsigned is
            variable v_on : std_logic;
            variable v_ci, v_alt : unsigned(2 downto 0);
            variable v_lv : unsigned(1 downto 0);
            variable v_sol : boolean;
            variable v_look : unsigned(1 downto 0);
        begin
            v_on := '0'; v_ci := col; v_lv := "11";
            if col = 4 then v_alt := "001"; else v_alt := col + 1; end if;
            v_sol := fl = "00" or fl = "11" or (fl = "10" and var(2) = '1');
            case k is
                when K_LIT =>
                    v_on := '1';
                    if lit = '1' then
                        if not v_sol and inner = '1' then v_ci := v_alt; end if;
                    elsif v_sol then
                        v_lv := "01";
                    elsif inner = '1' then
                        v_on := '0';
                    else
                        v_lv := "10";
                    end if;
                when K_MTR =>
                    v_look := var(1 downto 0);
                    if fl = "11" then v_look := "10"; end if;
                    v_on := '1';
                    case v_look is
                        when "00" =>   -- a bar
                            if fill = '1' then
                                if warn = '1' then v_ci := "100"; end if;
                            elsif v_sol then
                                v_ci := "101";
                            elsif inner = '1' then
                                v_on := '0';
                            end if;
                        when "01" =>   -- LED segments
                            if seg = '0' then
                                v_on := '0';
                            elsif fill = '1' then
                                if warn = '1' then v_ci := "100"; end if;
                            else
                                v_lv := "01";
                            end if;
                        when "10" =>   -- a slider: track and cap
                            if cap = '1' then
                                null;
                            elsif acen = '1' then
                                if fill = '0' then v_ci := "101"; end if;
                            else
                                v_on := '0';
                            end if;
                        when others => -- a framed fill
                            if fill = '0' and inner = '1' then
                                v_ci := "101"; v_lv := "01";
                            end if;
                    end case;
                when others =>
                    null;
            end case;
            return v_on & v_ci & v_lv;
        end function;
        -- coverage in eighths from a signed edge distance (1/8 units): a ramp about a pixel wide
        function f_cov(d : signed(7 downto 0); m : unsigned(1 downto 0)) return unsigned is
            variable v_s : signed(9 downto 0);
            variable v_c : signed(9 downto 0);
        begin
            if m = "00" then
                v_s := resize(d, 10);                      -- 1080 lines: 1 unit a pixel
            else
                v_s := resize(shift_right(d, 1), 10);      -- 720 lines (1.5 a pixel) and SD (about 2)
            end if;
            v_c := to_signed(4, 10) - v_s;
            if v_c < 0 then return to_unsigned(0, 4);
            elsif v_c > 8 then return to_unsigned(8, 4);
            else return unsigned(v_c(3 downto 0)); end if;
        end function;
        variable v_sol, v_esw, v_epie, v_ehd, v_ecr : boolean;
        variable v_on : std_logic;
        variable v_ci, v_alt : unsigned(2 downto 0);
        variable v_lv, v_look : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -- a scope's face and a trace's field (their rims are the element's colour)
            v_sol  := st_fill = "00" or st_fill = "11" or (st_fill = "10" and f21_var(2) = '1');
            v_esw  := st_pv(0) = '1' and (st_pv(3) = '0' or f21_var(0) = '1');
            v_epie := st_pv(3) = '1' and (st_pv(0) = '0' or f21_var(0) = '0');
            v_ehd  := st_pv(2) = '1' and (f21_var(1) = '1' or (st_pv(0) = '0' and st_pv(3) = '0'));
            v_ecr  := st_pv(1) = '1';
            if f21_col = 4 then v_alt := "001"; else v_alt := f21_col + 1; end if;
            v_on := '1'; v_ci := f21_col; v_lv := "11";
            if f21_kind = K_POL then
                if v_esw and f21_swl = '1' then v_ci := "111";
                elsif v_ehd and f21_hs = '1' then v_ci := "111";
                elsif v_ehd and (f21_hm = '1' or f21_hh = '1') then null;
                elsif f21_blip = '1' then
                    v_ci := "100";
                    if v_esw and f21_sw2 = '0' then v_lv := "01"; end if;
                elsif f21_ctr = '1' then null;
                elsif f21_rs = "001" and f21_thin = '1' then null;
                elsif f21_rs = "010" then
                    if f21_thin = '0' then v_ci := v_alt; v_lv := "01"; end if;
                elsif f21_rs = "011" and (f21_thin = '1' or f21_dbl = '1') then
                    if f21_pie = '0' then v_ci := "101"; end if;
                elsif f21_rs = "100" and f21_thin = '1' and f21_dash = '1' then null;
                elsif f21_rs = "101" and f21_thin = '1' then v_lv := "10";
                elsif f21_rs = "101" and f21_tickz = '1' and f21_tick = '1' then null;
                elsif f21_rs = "110" and f21_dotz = '1' and f21_dot = '1' then null;
                elsif f21_rs = "111" and (f21_thin = '1' or f21_dbl = '1') then null;
                elsif v_epie and f21_r34 = '1' then
                    if f21_pie = '1' then v_lv := "10"; else v_ci := "101"; v_lv := "01"; end if;
                elsif v_ecr and f21_cross = '1' then v_lv := "01";
                elsif v_esw and f21_sw1 = '1' then v_lv := "10";
                elsif v_esw and f21_sw2 = '1' then v_lv := "01";
                elsif v_sol then v_ci := "101"; v_lv := "01";
                else v_on := '0';
                end if;
            else   -- a trace: a line, a line over a dim fill, stepped bars, a solid fill
                v_look := f21_var(1 downto 0) xor (s_gx & '0');   -- S9: line <-> stepped, line over fill <-> solid
                if f21_tl = '1' and v_look /= "10" then null;
                elsif v_look(1) = '1' and f21_seg = '1' and f21_fill = '1' then
                    if v_look(0) = '1' then v_lv := "10"; end if;
                elsif v_look = "01" and f21_fill = '1' then v_lv := "01";
                elsif f21_grid = '1' then v_ci := "101"; v_lv := "10";
                elsif v_sol then v_ci := "101"; v_lv := "01";
                else v_on := '0';
                end if;
            end if;
            if f21_kind = K_POL or f21_kind = K_TRC then
                f22_pi <= v_on & v_ci & v_lv;
                f22_pr <= '1' & f21_col & "11";
            else
                -- (S9 swaps a meter's look: bar <-> slider, LED segments <-> framed fill)
                f22_pi <= f_wid(f21_kind, '1', f21_fill, f21_cap, f21_seg, f21_warn, f21_acen, f21_lit, f21_col,
                                f21_var xor ("00" & s_gx & '0'), st_fill);
                f22_pr <= f_wid(f21_kind, '0', f21_fill, f21_cap, f21_seg, f21_warn, f21_acen, f21_lit, f21_col,
                                f21_var xor ("00" & s_gx & '0'), st_fill);
            end if;
            if f21_fm /= "00" then
                f22_co <= f_cov(f21_sdo, s_aam);
            elsif f21_val = '0' then
                f22_co <= (others => '0');
            elsif f21_sq = '1' then
                if f21_bin = '1' then f22_co <= to_unsigned(8, 4); else f22_co <= (others => '0'); end if;
            else
                f22_co <= f_cov(f21_sdo, s_aam);
            end if;
            if f21_rsq = '1' then
                if f21_iin = '1' then f22_ci <= to_unsigned(8, 4); else f22_ci <= (others => '0'); end if;
            else
                f22_ci <= f_cov(f21_sdi, s_aam);
            end if;
            f22_cm <= f21_cm; f22_fm <= f21_fm;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S23 .. S31: the two colours merged, palette (colour x level) twice, luma blended by coverage,
    -- chroma smoothing, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        -- frame, widget, panel, background in priority order; scanlines -> palette index
        function f_mg(w : unsigned(5 downto 0); cm : std_logic_vector(10 downto 0);
                      bg : unsigned(1 downto 0); px : unsigned(3 downto 0)) return unsigned is
            variable v_ci : unsigned(2 downto 0);
            variable v_lv : unsigned(1 downto 0);
        begin
            v_ci := "000"; v_lv := "00";
            if cm(0) = '0' then
                null;
            elsif cm(3 downto 2) = "01" or cm(3 downto 2) = "10" then
                v_ci := unsigned(cm(6 downto 4)); v_lv := "11";
            elsif w(5) = '1' then
                v_ci := w(4 downto 2); v_lv := w(1 downto 0);
            elsif cm(3 downto 2) = "11" then
                v_ci := "101"; v_lv := "01";
            elsif bg = "01" and cm(9) = '1' then
                v_ci := "101"; v_lv := "10";
            elsif bg = "11" then
                v_ci := "101"; v_lv := "01";
            end if;
            if bg = "10" and cm(10) = '1' and v_lv(1) = '1' then
                v_lv := v_lv - 1;
            end if;
            return px & v_lv & v_ci;
        end function;
        variable v_a, v_b : unsigned(5 downto 0);
        variable v_cv : unsigned(3 downto 0);
        variable v_cmb : std_logic_vector(10 downto 0);
        variable v_s  : unsigned(12 downto 0);
        variable v_g0, v_g1, v_g2 : signed(14 downto 0);
        variable v_y  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- S23: the colour on each side of the nearer edge (near the body's edge: ring over what is
            -- behind; inside it: the inside over the ring) and the coverage; both merged
            v_cmb := f22_cm;
            if f22_fm /= "00" then   -- a frame corner over what is behind it (the fillet: outside the circle)
                v_a := (others => '0'); v_b := (others => '0'); v_cmb(3 downto 2) := "00";
                if f22_fm = "10" then v_cv := to_unsigned(8, 4) - f22_co; else v_cv := f22_co; end if;
            elsif f22_co /= 8 then
                v_a := f22_pr; v_b := (others => '0'); v_cv := f22_co;
            else
                v_a := f22_pi; v_b := f22_pr; v_cv := f22_ci;
            end if;
            f23_ia <= f_mg(v_a, f22_cm, st_bg, s_palx);
            f23_ib <= f_mg(v_b, v_cmb, st_bg, s_palx);
            f23_cv <= v_cv;
            -- S24 .. S26: the palette table twice (address, table, into fabric)
            pal_ra <= f23_ia; pal2_ra <= f23_ib; f24_cv <= f23_cv;
            f25_cv <= f24_cv;
            f26_a <= pal_q; f26_b <= pal2_q; f26_cv <= f25_cv;
            -- S27: the luma difference; chroma from the nearer colour
            f27_yd <= signed(resize(unsigned(f26_a(29 downto 20)), 11)) - signed(resize(unsigned(f26_b(29 downto 20)), 11));
            f27_yb <= unsigned(f26_b(29 downto 20));
            if f26_cv(3 downto 2) /= "00" then
                f27_u <= unsigned(f26_a(19 downto 10)); f27_v <= unsigned(f26_a(9 downto 0));
            else
                f27_u <= unsigned(f26_b(19 downto 10)); f27_v <= unsigned(f26_b(9 downto 0));
            end if;
            f27_cv <= f26_cv;
            -- S28: (A - B) x coverage (eighths)
            if f27_cv(3) = '1' then
                f28_yp <= shift_left(resize(f27_yd, 15), 3);
            else
                v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0');
                if f27_cv(0) = '1' then v_g0 := resize(f27_yd, 15); end if;
                if f27_cv(1) = '1' then v_g1 := shift_left(resize(f27_yd, 15), 1); end if;
                if f27_cv(2) = '1' then v_g2 := shift_left(resize(f27_yd, 15), 2); end if;
                f28_yp <= v_g0 + v_g1 + v_g2;
            end if;
            f28_yb <= f27_yb;
            -- S29: B + that / 8
            v_y := signed(resize(f28_yb, 16)) + resize(shift_right(f28_yp, 3), 16);
            f29_y <= unsigned(v_y(9 downto 0));
            -- S30: [1 2 2 2 1] / 8 on U and V (HD HDMI bars); luma sharp, centred alike
            w_u0 <= f27_u; w_u1 <= w_u0; w_u2 <= w_u1; w_u3 <= w_u2;
            w_v0 <= f27_v; w_v1 <= w_v0; w_v2 <= w_v1; w_v3 <= w_v2;
            v_s := resize(f27_u, 13) + resize(w_u0 & '0', 13) + resize(w_u1 & '0', 13)
                   + resize(w_u2 & '0', 13) + resize(w_u3, 13) + 4;
            f30_u <= v_s(12 downto 3);
            v_s := resize(f27_v, 13) + resize(w_v0 & '0', 13) + resize(w_v1 & '0', 13)
                   + resize(w_v2 & '0', 13) + resize(w_v3, 13) + 4;
            f30_v <= v_s(12 downto 3);
            f30_y <= f29_y;
            -- S31: gate (U and V exchanged for the hardware)
            if s_av(33) = '1' then
                s_out.y <= std_logic_vector(f30_y);
                s_out.u <= std_logic_vector(f30_v);
                s_out.v <= std_logic_vector(f30_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(33);
            s_out.field_n <= s_sy(39)(2);
            s_out.vsync_n <= s_sy(39)(1);
            s_out.hsync_n <= s_sy(39)(0);
        end if;
    end process;

    data_out <= s_out;

end architecture binnacle;
