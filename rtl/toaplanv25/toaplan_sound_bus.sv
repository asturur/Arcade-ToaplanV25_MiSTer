// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none
// Board wiring around the stock V25, not a device timing or mixer model.
module toaplan_sound_bus #(
    parameter NITRO_FILE = "rtl/toaplanv25/nitro.hex",
    parameter TURBO_FILE = "rtl/toaplanv25/turbo.hex"
) (
    input  wire logic        clk, rst, release_cpu, pause_request,
    input  wire logic   sync_hold,
    output logic        paused, pause_safe, frozen,
    input  var toaplan_profiles::board_t board_id,
    input  wire logic [7:0]  dip_a, dip_b, region,
    input  wire logic        irq4,
    input  wire logic [7:0]  cabinet_a, cabinet_b, ym_b_status, oki_b_status,
    output logic        ym_b_write, oki_b_write,
    input  wire logic [7:0]  player1, player2, player3,
    input  wire logic        v25_hold_req, // Logical 68000 request, held through refresh
    output logic        v25_hldak,         // Current grant, before the U68 delay
    output logic [14:0] sound_rom_addr,
    input  wire logic [7:0]  sound_rom_data,
    input  wire logic        eeprom_do,
    output logic        eeprom_cs, eeprom_sk, eeprom_di,
    output logic        shared_valid, shared_write,
    output logic [14:0] shared_addr,
    output logic [7:0]  shared_wdata,
    input  wire logic [7:0]  shared_rdata,
    input  wire logic [7:0]  ym_status, oki_status,
    output logic        ym_write, oki_write, ym_data_port,
    output logic [7:0]  device_data,
    output logic        fault,
    output logic [19:0] debug_pc,

    input  wire logic        state_req, state_write, state_commit,
    input  wire logic [5:0]  state_addr,
    input  wire logic [63:0] state_data,
    output logic        state_ack,
    output logic [63:0] state_q,
    output toaplan_probe_pkg::v25_probe_t probe
);
    import toaplan_profiles::*;
    localparam [5:0] STATE_WORDS = SOUND_CPU_WORDS;
    localparam [5:0] CLOCK_WORD = 6'd44;
    // Register reset and release at the chip boundary.
    logic running = 1'b0;
    always_ff @(posedge clk) running <= !rst && release_cpu;
    wire snapshot_ready;
    wire chip_frozen;
    assign frozen = running && chip_frozen;
    assign paused = sync_hold || (pause_request && (!running || snapshot_ready));
    logic [7:0] fraction;
    logic osc_tick;

    // Register the private request and its address before the chip's decode.
    // The caller holds address, direction and data until acknowledgement.
    logic state_access;
    logic [5:0] chip_state_addr;
    wire state_apply = !rst && paused && state_commit;
    wire chip_state_ack;
    wire [63:0] chip_state_q;
    logic [7:0] next_fraction;
    logic reset_ack, clock_word_q;
    always_ff @(posedge clk) begin
        state_access <= !rst && paused && state_req && state_addr<STATE_WORDS;
        if (state_req) chip_state_addr <= state_addr;
        reset_ack <= !rst && state_access && !running;
        if (rst) begin
            next_fraction <= 8'd0;
            clock_word_q <= 1'b0;
        end else if (state_access) begin
            clock_word_q <= chip_state_addr==CLOCK_WORD;
            if (state_write && chip_state_addr==CLOCK_WORD) next_fraction <= state_data[10:3];
        end
    end
    assign state_ack = chip_state_ack || reset_ack;
    assign state_q = clock_word_q ? {53'd0,fraction,running ? chip_state_q[2:0] : 3'd0} :
                     running ? chip_state_q : 64'd0;

    // TP-022 needs the exact 25/162 ratio. Use the same modulus for all boards.
    wire [8:0] sum = {1'b0,fraction} + {1'b0,cpu_phase_step(board_id)};
    always_ff @(posedge clk) begin
        if (rst) begin
            fraction <= '0;
            osc_tick <= 0;
        end else if (state_apply) begin
            fraction <= next_fraction;
            osc_tick <= 1'b0;
        end else if (paused || frozen) osc_tick <= 1'b0;
        else begin
            osc_tick <= sum>=9'd162;
            fraction <= sum>=9'd162 ? 8'(sum-9'd162) : sum[7:0];
        end
    end

    logic [7:0] nitro [0:255], turbo [0:255], trial [0:255];
    initial begin
        $readmemh(NITRO_FILE,nitro);
        $readmemh(TURBO_FILE,turbo);
        $readmemh("rtl/toaplanv25/dt7.hex",trial);
    end
    wire [7:0] opcode;
    features_t straps;
    // The loader changes board only under reset. Keep its decode off the V25 read path.
    always_ff @(posedge clk) if (rst) straps <= features(board_id);
    wire fixeight = straps.fx_io;
    wire knuckle = straps.kb_io;
    logic dt7;
    always_ff @(posedge clk) if (rst) dt7 <= board_id==DT7;
    wire [7:0] decoded = dt7 ? trial[opcode] : straps.plain_opcodes ? opcode : fixeight ? turbo[opcode] : nitro[opcode];
    wire [19:0] address;
    wire read_op, mreq_n, mstb_n, iostb_n, drive_data;
    wire control_oe;
    wire active = running && control_oe && !mreq_n && !mstb_n;
    // The hold registers on the next edge, so exclude both a live and a newly generated pulse.
    assign pause_safe = !frozen && (!running || !control_oe || (mreq_n && mstb_n && iostb_n)) &&
                        !osc_tick && sum<9'd162 && !v25_hold_req && !v25_hldak;
    logic strobe_seen;
    always_ff @(posedge clk) strobe_seen <= active;
    wire first = active && !strobe_seen;
    wire write_byte = first && !read_op && drive_data;

    function automatic logic [2:0] decode_address(input logic kb, fx, early, input logic [19:0] addr);
        logic io_page, ram_hit, ym_hit, oki_hit;
        logic [4:0] port_bits;
        // The audio ports differ only in A14 and the low nibble.
        io_page = !(|{addr[19:15],addr[13:4]});
        port_bits = {addr[14],addr[3:0]};
        ram_hit = (kb && addr[19:11]==0) || (!kb && addr[19]);
        ym_hit = io_page && ((kb && port_bits[4:1]==4'h8) ||
                            (fx && port_bits[4:1]==4'h5) ||
                            (!kb && !fx && port_bits[4:1]==0));
        oki_hit = io_page && ((kb && port_bits==5'h12) || (fx && port_bits==5'h0c) ||
                              (early && port_bits==5'h04));
        return {ram_hit,ym_hit,oki_hit};
    endfunction

    // The daughterboard has two copies of the sound pair, 4 bytes apart.
    function automatic logic [5:0] trial_map(input logic [19:0] a);
        case (a[19:15])
            5'h00,5'h01,5'h08,5'h0c,5'h0e,5'h1f: return 6'b100000;
            default: ;
        endcase
        case (a)
            20'h58000,20'h58001: return 6'b010000;
            20'h58002: return 6'b001000;
            20'h58004,20'h58005: return 6'b000100;
            20'h58006: return 6'b000010;
            20'h58008,20'h5800a: return 6'b000001;
            default: return 0;
        endcase
    endfunction
    wire ram_sel, ym_sel, oki_sel;
    assign {ram_sel,ym_sel,oki_sel} = decode_address(knuckle,fixeight,straps.early_oki,address);
    // T1 presents the byte address before any external memory strobe.
    logic [2:0] decode_q, player_q;
    logic rom_q, odd_q, ym_b, oki_b, link_port;
    always_ff @(posedge clk) begin
        {decode_q,ym_b,oki_b,link_port} <= dt7 ? trial_map(address) : {ram_sel,ym_sel,oki_sel,3'b000};
        {rom_q,odd_q} <= {knuckle && address[19],address[0]};
        player_q <= fixeight ? {address==20'h00004,address==20'h00002,address==20'h00000} : 3'd0;
    end
    wire live_ram = decode_q[2], live_ym = decode_q[1], live_oki = decode_q[0];

    assign sound_rom_addr = address[14:0];
    assign shared_addr = address[14:0];
    assign shared_wdata = device_data;
    assign shared_valid = active && live_ram && (read_op || write_byte);
    assign shared_write = write_byte;
    assign ym_b_write = ym_b && write_byte;
    assign oki_b_write = oki_b && write_byte;
    assign ym_write = write_byte && live_ym;
    assign ym_data_port = address[0];
    assign oki_write = write_byte && live_oki;
    logic [7:0] read_data;
    always_comb begin
        if (live_ram) read_data = shared_rdata;
        else if (rom_q) read_data = sound_rom_data;
        else if (live_ym && odd_q) read_data = ym_status;
        else if (live_oki) read_data = oki_status;
        else if (ym_b && odd_q) read_data = ym_b_status;
        else if (oki_b) read_data = oki_b_status;
        else if (link_port) read_data = 8'd0;
        else if (player_q[0]) read_data = player1;
        else if (player_q[1]) read_data = player2;
        else if (player_q[2]) read_data = player3;
        else read_data = 8'hff;
    end
    wire [7:0] port0, port0_oe;
    wire [7:0] port1, port1_oe;
    wire [7:0] serial_port = dt7 ? (port1 & port1_oe) : (port0 & port0_oe);
    assign {eeprom_di,eeprom_sk} = serial_port[6:5];
    assign eeprom_cs = running && (fixeight || dt7) && serial_port[4];

    wire [7:0] port2, port2_oe;
    // The K firmware selects both HOLD pins in PMC2. YIELD and RECLAIM
    // float the bus too, so neither a floating bus nor P26 alone is a grant.
    assign v25_hldak = knuckle && port2_oe[6] && !port2[6] && !control_oe && !drive_data;
    // NEC Fig 5-17: if /HLDAK rises before the host finishes, release
    // physical P27 until the chip takes control for refresh. Observe at
    // SYS, even when a grant ended before U68's second pixel-clock sample.
    logic grant_q, yield_for_refresh;
    wire hold_pin = knuckle && v25_hold_req && !yield_for_refresh;
    always_ff @(posedge clk) begin
        grant_q <= running && v25_hldak;
        if (!running || control_oe) yield_for_refresh <= 1'b0;
        else if (grant_q && !v25_hldak && v25_hold_req) yield_for_refresh <= 1'b1;
    end
    // Active low, LSB first. Byte 2 echoes the other seat's Start at bit 7
    // for the service-exit region check. Byte 3 must stay high.
    logic [1:0][31:0] chain;
    logic [3:2] strobes;
    always_ff @(posedge clk) begin
        strobes <= port2[3:2];
        if (!running || !dt7) begin
            chain <= '1;
            strobes <= '0;
        end else if (port2[2] && !strobes[2]) begin
            chain[0] <= ~{8'd0,player2[7],7'd0,cabinet_a,player1};
            chain[1] <= ~{8'd0,player1[7],7'd0,cabinet_b,player2};
        end else if (port2[3] && !strobes[3]) begin
            for (int p=0; p<2; p++) chain[p] <= {1'b1,chain[p][31:1]};
        end
    end
    // Fixed digital controls give zero on the four comparator channels.
    wire [7:0] comparator = {4'd0,{4{port0==0}}};
    nuv35_chip u_v25 (
        .clk_i(clk), .rst_ni(running), .osc_tick_i(osc_tick),
        .rxd_i(2'b11), .cts_ni(2'b11), .txd_o(), .txd_oe_o(), .cts0_o(), .cts0_oe_o(),
        .port0_i(dt7 ? 8'hff : fixeight ? {eeprom_do,7'd0} : straps.swap_dips ? ~dip_a : ~dip_b),
        .port1_i(dt7 ? {eeprom_do,3'b000,2'b11,!irq4,1'b1} : ~region),
        .port2_i(dt7 ? {1'b0,port2[6:2],chain[1][0],chain[0][0]} : {hold_pin, 7'h7f}),
        .portt_i(dt7 ? comparator : straps.swap_dips ? ~dip_b : ~dip_a),
        .port0_o(port0), .port0_oe_o(port0_oe), .port1_o(port1), .port1_oe_o(port1_oe), .port2_o(port2), .port2_oe_o(port2_oe),
        .opcode_decoded_i(decoded), .opcode_raw_o(opcode), .opcode_fetch_o(),
        .bus_addr_o(address), .bus_data_o(device_data), .bus_data_i(read_data), .ready_i(1'b1),
        .bus_data_oe_o(drive_data), .bus_read_o(read_op), .bus_mreq_no(mreq_n), .bus_mstb_no(mstb_n),
        .bus_iostb_no(iostb_n), .refrq_no(), .halted_o(), .fault_o(fault), .debug_pc_o(debug_pc),
        .quiescent_o(), .unsupported_pck_o(), .clkout_o(),
        .snapshot_frozen_o(chip_frozen),
        .snapshot_request_i(pause_request), .snapshot_ready_o(snapshot_ready), .state_schema_o(), .state_word_count_o(),
        .state_schema_i(32'h4e55_5302), .state_restore_commit_i(state_apply), .state_data_i(state_data),
        .state_addr_i({26'd0,chip_state_addr}), .state_write_i(state_access && state_write),
        .state_read_i(state_access && !state_write), .state_data_o(chip_state_q),
        .state_ack_o(chip_state_ack), .state_error_o(), .bus_control_oe_o(control_oe)
    );
    // V25 bus and port 0 pins.
    assign probe = {mreq_n, mstb_n, iostb_n, read_op, 1'b1, drive_data, address, device_data, read_data, port0, port0_oe};
endmodule
`default_nettype wire
