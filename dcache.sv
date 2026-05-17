module data_cache (
    input clock,
    input reset,

    // From memory
    input MEM_TAG   Dmem2proc_transaction_tag,
    input MEM_BLOCK Dmem2proc_data,
    input MEM_TAG   Dmem2proc_data_tag,

    // From LSQ
    input ADDR  [`N_LOAD_FU-1:0]    load_addresses,
    input logic [`N_LOAD_FU-1:0]    load_valids,
    input sq_to_dc_pkt [`N_WAY-1:0] store_pkts,

    output logic [$clog2(`WB_SIZE)-1:0] wb_head,
    output logic [$clog2(`WB_SIZE)-1:0] wb_tail,
    output WB_ENTRY [`WB_SIZE-1:0] wb_mem,
    output CACHE_TAG [`NUM_BANKS-1:0][(1<<`BANK_OFFSET)-1:0][`D_CACHE_WAYS-1:0] tags,
    output logic [`NUM_BANKS-1:0][`LINES_PER_BANK-1:0][$bits(MEM_BLOCK)-1:0] cacheData,
    output logic [$clog2(`MSHR_SIZE)-1:0] mshr_head,
    output logic [$clog2(`MSHR_SIZE)-1:0] mshr_tail,    
    output MSHR_ENTRY [`MSHR_SIZE-1:0] mshr_mem,
    output logic [`MSHR_SIZE-1:0] mshr_entry_valid_mask,

    // To memory
    output MEM_COMMAND proc2Dmem_command,
    output ADDR        proc2Dmem_addr,
    output MEM_BLOCK   proc2Dmem_data,
    output MEM_SIZE    proc2Dmem_size,

    // To LSQ
    output DATA  [`N_LOAD_FU-1:0] read_data,
    output logic [`N_LOAD_FU-1:0] read_misses,
    output logic [`N_LOAD_FU-1:0] read_bankconf,
    output logic [`N_LOAD_FU-1:0] read_to_mem_sel,
    output logic [`N_WAY-1:0]     store_accepted,
    
    output DATA  load_wait_data,
    output logic load_wait_done
);

    // Bank and tag storage
    BANK_IDX  [`NUM_BANKS-1:0] bank_read_addresses, bank_write_addresses;
    BANK_IDX  [`N_LOAD_FU-1:0] load_raddr;
    BANK_IDX  [`N_WAY-1:0]     store_waddr;
    MEM_BLOCK [`NUM_BANKS-1:0] bank_read_data, bank_write_data;
    logic     [`NUM_BANKS-1:0] bank_write_enable;
    logic     [`NUM_BANKS-1:0][`N_LOAD_FU + `N_WAY -1:0] bank_requests, bank_grants;
    //CACHE_TAG [`NUM_BANKS-1:0][(1<<`BANK_OFFSET)-1:0][`D_CACHE_WAYS-1:0] tags, tags_next;
    CACHE_TAG [`NUM_BANKS-1:0][(1<<`BANK_OFFSET)-1:0][`D_CACHE_WAYS-1:0] tags_next;
    
    // Hit/miss tracking
    logic [`N_LOAD_FU-1:0] read_hits;
    logic [`N_WAY-1:0]     write_hits;
    logic [`N_LOAD_FU-1:0] read_evict_dirty;
    logic [`N_WAY-1:0]     write_evict_dirty;
    logic [`N_LOAD_FU-1:0] load_found_invalid;
    logic [`N_WAY-1:0]     store_found_invalid;
    BANK_IDX [`N_LOAD_FU-1:0] load_invalid_address;
    BANK_IDX [`N_WAY-1:0]     store_invalid_address;
    logic [`D_CACHE_WAY_BITS-1:0] random_way;
    logic [`N_LOAD_FU-1:0][`D_CACHE_WAY_BITS-1:0]  load_evict_way;
    logic [`N_WAY-1:0][`D_CACHE_WAY_BITS-1:0]      store_evict_way;
    logic [`N_LOAD_FU-1:0] load_way_available;
    logic [`N_WAY-1:0]     store_way_available;
    
    // MSHR queue signals
    typedef logic [$clog2(`MSHR_SIZE)-1:0] MSHR_PTR;
    MSHR_ENTRY  mshr_write_data;
    logic  mshr_write_valid, mshr_write_space;
    MSHR_ENTRY mshr_read_data;
    logic  mshr_read_valid, mshr_read_accept;
    //MSHR_ENTRY [`MSHR_SIZE-1:0] mshr_mem;
    MSHR_PTR [1:0] mshr_read_ptrs, mshr_write_ptrs;
    logic mshr_match_found;
    MSHR_PTR mshr_match_idx;
    logic [`N_LOAD_FU-1:0] load_in_mshr;
    logic [`N_WAY-1:0]     store_in_mshr;
    
    assign mshr_head = mshr_read_ptrs[0];
    assign mshr_tail = mshr_write_ptrs[0];

    // Writeback queue signals (single port)
    typedef logic [$clog2(`WB_SIZE)-1:0] WB_PTR;
    WB_ENTRY wb_write_data;
    logic wb_write_valid, wb_write_space;
    WB_ENTRY wb_read_data;
    logic wb_read_valid;
    logic wb_read_accept;
    //WB_ENTRY [`WB_SIZE-1:0] wb_mem;
    WB_PTR [1:0] wb_read_ptrs, wb_write_ptrs;
    logic wb_ready_to_issue;
    
    assign wb_head = wb_read_ptrs[0];
    assign wb_tail = wb_write_ptrs[0];
    
    // Memory request tracking
    logic [`N_LOAD_FU-1:0] load_mem_requests;
    logic [`N_WAY-1:0]     store_mem_requests;
    logic load_mem_grant, store_mem_grant, wb_mem_grant;
    logic [$clog2(`N_LOAD_FU)-1:0] granted_load_idx;
    logic [$clog2(`N_WAY)-1:0]     granted_store_idx;
    logic got_mem_data;
    MEM_TAG last_tag;
    
    // Bank and load FU tracking
    logic [`N_LOAD_FU-1:0][`BANK_BITS-1:0]  load_bank_id;
    logic [`N_LOAD_FU-1:0][`BANK_OFFSET-1:0]  load_set_id;
    logic [`N_WAY-1:0][`BANK_BITS-1:0]      store_bank_id;
    
    // Track which loads will capture evicted data this cycle
    logic [`N_LOAD_FU-1:0] load_captures_evict_data;
    logic [`N_WAY-1:0]     store_captures_evict_data;
    ADDR  [`N_LOAD_FU-1:0] load_evict_addr;
    ADDR  [`N_WAY-1:0]     store_evict_addr;
    
    // Store ordering
    logic [`N_WAY-1:0] store_can_proceed;

    // WB port assignment signals (single port)
    logic [`N_LOAD_FU + `N_WAY - 1:0] wb_port_requests;
    logic [`N_LOAD_FU + `N_WAY - 1:0] wb_port_grants;
    logic [`N_LOAD_FU-1:0] load_has_wb_space;
    logic [`N_WAY-1:0] store_has_wb_space;
    
    // WB conflict tracking - NEW
    logic [`N_LOAD_FU-1:0] load_in_wb;
    logic [`N_WAY-1:0]     store_in_wb;
    
    // NEW: Track which WB entry each store matches
    WB_PTR [`N_WAY-1:0] store_wb_match_idx;
    
    assign got_mem_data = (Dmem2proc_data_tag != 0);
    assign read_misses = ~read_hits & load_valids & ~read_bankconf;
    assign proc2Dmem_size = DOUBLE;

    // Random victim selection
    lfsr victim_lottery (
        .clock(clock),
        .reset(reset),
        .random(random_way)
    );

    // Detect whether an incoming store is to the same MEM_BLOCK as an earlier incoming store
    logic [`N_WAY-1:0] matches_earlier_store;
    always_comb begin
        matches_earlier_store[0] = 1'b0;
        for(int i = 1; i < `N_WAY; i++) begin 
            for(int n = 0; n < i; n++) begin
                if (store_pkts[n].addr[15:3] == store_pkts[i].addr[15:3]) matches_earlier_store[i] |= 1'b1;
            end
        end
    end

    // ===== MSHR Queue =====
    queue #(
        .T(MSHR_ENTRY),
        .PTR_WIDTH($clog2(`MSHR_SIZE)),
        .PORTS(1)
    ) mshr_queue (
        .clock(clock),
        .reset(reset),
        
        .write_data(mshr_write_data),
        .write_valid(mshr_write_valid),
        .write_space(mshr_write_space),
        .write_ptrs(mshr_write_ptrs),
        
        .read_data(mshr_read_data),
        .read_valid(mshr_read_valid),
        .read_accept(mshr_read_accept),
        .read_ptrs(mshr_read_ptrs),
        
        .mem_out(mshr_mem),
        .mem_in(mshr_mem),
        
        .occupancy(),
        
        .restore(1'b0),
        .restore_ptr('0),
        .restore_is_full(1'b0)
    );

    // ===== Writeback Queue (single port) =====
    WB_ENTRY [`WB_SIZE-1:0] wb_mem_in;  // NEW: For updating WB entries
    
    queue #(
        .T(WB_ENTRY),
        .PTR_WIDTH($clog2(`WB_SIZE)),
        .PORTS(1)
    ) wb_queue (
        .clock(clock),
        .reset(reset),
        
        .write_data(wb_write_data),
        .write_valid(wb_write_valid),
        .write_space(wb_write_space),
        .write_ptrs(wb_write_ptrs),
        
        .read_data(wb_read_data),
        .read_valid(wb_read_valid),
        .read_accept(wb_read_accept),
        .read_ptrs(wb_read_ptrs),
        
        .mem_out(wb_mem),
        .mem_in(wb_mem_in),  // CHANGED: Use wb_mem_in for updates
        
        .occupancy(),
        
        .restore(1'b0),
        .restore_ptr('0),
        .restore_is_full(1'b0)
    );

    logic [`WB_SIZE-1:0] wb_entry_valid_mask;
    
    // Compute validity mask once (parallel logic)
    always_comb begin
        for (int n = 0; n < `MSHR_SIZE; n++) begin
            if (mshr_write_ptrs[0] > mshr_read_ptrs[0]) begin
                mshr_entry_valid_mask[n] = (n >= mshr_read_ptrs[0] && n < mshr_write_ptrs[0]);
            end else if (mshr_write_ptrs[0] < mshr_read_ptrs[0]) begin
                mshr_entry_valid_mask[n] = (n >= mshr_read_ptrs[0] || n < mshr_write_ptrs[0]);
            end else begin
                mshr_entry_valid_mask[n] = mshr_read_valid;
            end
        end
    end

    // Compute WB validity mask
    always_comb begin
        for (int n = 0; n < `WB_SIZE; n++) begin
            if (wb_write_ptrs[0] > wb_read_ptrs[0]) begin
                wb_entry_valid_mask[n] = (n >= wb_read_ptrs[0] && n < wb_write_ptrs[0]);
            end else if (wb_write_ptrs[0] < wb_read_ptrs[0]) begin
                wb_entry_valid_mask[n] = (n >= wb_read_ptrs[0] || n < wb_write_ptrs[0]);
            end else begin
                wb_entry_valid_mask[n] = wb_read_valid;
            end
        end
    end

    // ===== MSHR Management =====
    always_comb begin
        MSHR_PTR mshr_head, mshr_tail;
        
        mshr_head = mshr_read_ptrs[0];
        mshr_tail = mshr_write_ptrs[0];
        
        // Check for matching response in MSHR
        mshr_match_found = 0;
        mshr_match_idx = 0;

        if (mshr_read_valid && mshr_read_data.mem_tag == Dmem2proc_data_tag && got_mem_data) begin
            mshr_match_found = 1'b1;
            mshr_match_idx = mshr_read_ptrs[0];
        end
        
        // Retire matched entry
        mshr_read_accept = mshr_match_found;
        
        // Check if each load already has an MSHR entry
        load_in_mshr = '0;
        for(int i = 0; i < `MSHR_SIZE; i++) begin
            if (mshr_entry_valid_mask[i]) begin
                for(int r = 0; r < `N_LOAD_FU; r++) begin
                    if(load_addresses[r][15:3] == mshr_mem[i].addr[15:3]) begin
                        load_in_mshr[r] = 1;
                    end
                end
            end
        end
        
        // Check if each store already has an MSHR entry
        store_in_mshr = '0;
        for(int i = 0; i < `MSHR_SIZE; i++) begin
            if (mshr_entry_valid_mask[i]) begin
                for(int r = 0; r < `N_WAY; r++) begin
                    if(store_pkts[r].addr[15:3] == mshr_mem[i].addr[15:3]) begin
                        store_in_mshr[r] = 1;
                    end
                end
            end
        end
    end

    // ===== WB Conflict Detection - NEW =====
    always_comb begin
        // Check if each load conflicts with WB queue
        load_in_wb = '0;
        for(int i = 0; i < `WB_SIZE; i++) begin
            if (wb_entry_valid_mask[i]) begin
                for(int r = 0; r < `N_LOAD_FU; r++) begin
                    if(load_addresses[r][15:3] == wb_mem[i].addr[15:3]) begin
                        load_in_wb[r] = 1;
                    end
                end
            end
        end
        
        // Check if each store conflicts with WB queue and find match index
        store_in_wb = '0;
        store_wb_match_idx = '0;
        for(int i = 0; i < `WB_SIZE; i++) begin
            if (wb_entry_valid_mask[i]) begin
                for(int r = 0; r < `N_WAY; r++) begin
                    if(store_pkts[r].addr[15:3] == wb_mem[i].addr[15:3]) begin
                        store_in_wb[r] = 1;
                        store_wb_match_idx[r] = i[$clog2(`WB_SIZE)-1:0];
                    end
                end
            end
        end
    end

    // ===== Writeback Buffer Management =====
    assign wb_ready_to_issue = wb_read_valid;

    always_comb begin
        tags_next = tags;
        
        // Check if concurrent stores will dirty the evicted line
        for (int n = 0; n < `N_WAY; n++) begin
            if (write_hits[n] && store_pkts[n].valid) begin
                tags_next[`GET_BANK(store_pkts[n].addr)][`GET_SET(store_pkts[n].addr)][store_waddr[n][`D_CACHE_WAY_BITS-1:0]].dirty = 1'b1;
            end
        end
    end

    // ===== Process incoming loads =====
    always_comb begin
        read_hits = '0;
        load_raddr = '0;
        load_found_invalid = '0;
        load_invalid_address = '0;
        read_evict_dirty = '0;
        load_bank_id = '0;
        load_set_id = '0;
        load_evict_way = '0;
        load_evict_addr = '0;
        load_way_available = '1;

        for(int r = 0; r < `N_LOAD_FU; r++) begin : process_loads
            load_bank_id[r] = `GET_BANK(load_addresses[r]);
            load_set_id[r] = `GET_SET(load_addresses[r]);
            load_way_available[r] = 1'b1;
            
            for(int w = 0; w < `D_CACHE_WAYS; w++) begin : check_load_way
                CACHE_TAG current_way;
                current_way = tags[load_bank_id[r]][load_set_id[r]][w];
                
                if(load_valids[r] && current_way.tags == `GET_TAG(load_addresses[r]) &&
                   current_way.valid && ~load_in_wb[r] && !current_way.evicting) begin
                    read_hits[r] = 1'b1;
                    load_raddr[r] = {`GET_SET(load_addresses[r]), w[`D_CACHE_WAY_BITS-1:0]};
                end else if(!current_way.valid && load_valids[r] && !current_way.evicting) begin
                    load_found_invalid[r] = 1'b1;
                    load_invalid_address[r] = {`GET_SET(load_addresses[r]), w[`D_CACHE_WAY_BITS-1:0]};
                end
            end
            
            if(load_valids[r] && !read_hits[r]) begin
                if(load_found_invalid[r]) begin
                    load_evict_way[r] = load_invalid_address[r][`D_CACHE_WAY_BITS-1:0];
                end else if(!tags[`GET_BANK(load_addresses[r])][`GET_SET(load_addresses[r])][random_way].evicting) begin
                    load_evict_way[r] = random_way;
                end else begin
                    load_way_available[r] = 1'b0;
                    for(int w = 0; w < `D_CACHE_WAYS; w++) begin
                        if(!tags[`GET_BANK(load_addresses[r])][`GET_SET(load_addresses[r])][w].evicting) begin
                            load_evict_way[r] = w[`D_CACHE_WAY_BITS-1:0];
                            load_way_available[r] = 1'b1;
                        end
                    end
                end
                
                load_raddr[r] = {`GET_SET(load_addresses[r]), load_evict_way[r]};
                read_evict_dirty[r] = load_way_available[r] && 
                                      tags_next[`GET_BANK(load_addresses[r])][`GET_SET(load_addresses[r])][load_evict_way[r]].dirty;
                
                load_evict_addr[r] = {tags[`GET_BANK(load_addresses[r])][`GET_SET(load_addresses[r])][load_evict_way[r]].tags,
                                     `GET_SET(load_addresses[r]), load_bank_id[r], 3'b0};
            end
        end
    end

    // ===== Process incoming stores =====
    always_comb begin
        write_hits = '0;
        store_waddr = '0;
        store_found_invalid = '0;
        store_invalid_address = '0;
        write_evict_dirty = '0;
        store_bank_id = '0;
        store_evict_way = '0;
        store_evict_addr = '0;
        store_way_available = '1;

        for(int r = 0; r < `N_WAY; r++) begin : process_stores
            store_bank_id[r] = `GET_BANK(store_pkts[r].addr);
            
            for(int w = 0; w < `D_CACHE_WAYS; w++) begin : check_store_way
                CACHE_TAG current_way;
                current_way = tags[`GET_BANK(store_pkts[r].addr)][`GET_SET(store_pkts[r].addr)][w];
                
                if(store_pkts[r].valid && current_way.tags == `GET_TAG(store_pkts[r].addr) && 
                   current_way.valid && !current_way.evicting) begin
                    write_hits[r] = 1'b1;
                    store_waddr[r] = {`GET_SET(store_pkts[r].addr), w[`D_CACHE_WAY_BITS-1:0]};
                end else if(!current_way.valid && store_pkts[r].valid && !current_way.evicting) begin
                    store_found_invalid[r] = 1'b1;
                    store_invalid_address[r] = {`GET_SET(store_pkts[r].addr), w[`D_CACHE_WAY_BITS-1:0]};
                end
            end
            
            if(store_pkts[r].valid && !write_hits[r]) begin
                if(store_found_invalid[r]) begin
                    store_evict_way[r] = store_invalid_address[r][`D_CACHE_WAY_BITS-1:0];
                end else if(!tags[`GET_BANK(store_pkts[r].addr)][`GET_SET(store_pkts[r].addr)][random_way].evicting) begin
                    store_evict_way[r] = random_way;
                end else begin
                    store_way_available[r] = 1'b0;
                    for(int w = 0; w < `D_CACHE_WAYS; w++) begin
                        if(!tags[`GET_BANK(store_pkts[r].addr)][`GET_SET(store_pkts[r].addr)][w].evicting) begin
                            store_evict_way[r] = w[`D_CACHE_WAY_BITS-1:0];
                            store_way_available[r] = 1'b1;
                        end
                    end
                end
                
                store_waddr[r] = {`GET_SET(store_pkts[r].addr), store_evict_way[r]};
                write_evict_dirty[r] = store_way_available[r] && 
                                      tags_next[`GET_BANK(store_pkts[r].addr)][`GET_SET(store_pkts[r].addr)][store_evict_way[r]].dirty;
                
                store_evict_addr[r] = {tags[`GET_BANK(store_pkts[r].addr)][`GET_SET(store_pkts[r].addr)][store_evict_way[r]].tags,
                                      `GET_SET(store_pkts[r].addr), store_bank_id[r], 3'b0};
            end
        end
    end

    // ===== WB Port Assignment with Single Priority Selector =====
    always_comb begin
        wb_port_requests = '0;
        
        // Stores have lower priority (lower indices)
        for(int r = 0; r < `N_WAY; r++) begin
            wb_port_requests[r] = store_captures_evict_data[r];
        end

        // Loads have higher priority (higher indices)
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            wb_port_requests[`N_WAY + r] = load_captures_evict_data[r];
        end
    end
    
    // Check WB space - just check if queue has space
    always_comb begin
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            load_has_wb_space[r] = wb_write_space;
        end
        
        for(int r = 0; r < `N_WAY; r++) begin
            store_has_wb_space[r] = wb_write_space;
        end
    end

    // ===== Determine which stores can proceed (in order) =====
    always_comb begin
        for(int r = 0; r < `N_WAY; r++) begin
            logic can_hit, can_miss;
            
            // NEW: Treat store WB matches as hits
            can_hit = (write_hits[r] || store_in_wb[r]) && store_way_available[r] && !store_in_mshr[r];
            can_miss = !write_hits[r] && !store_in_wb[r] && store_way_available[r] && mshr_write_space && 
                (!write_evict_dirty[r] || store_has_wb_space[r]) && !store_in_mshr[r];
            
            store_can_proceed[r] = store_pkts[r].valid && !matches_earlier_store[r] && (can_hit || can_miss);
        end
        
        // Enforce ordering
        for(int r = 1; r < `N_WAY; r++) begin
            for(int p = 0; p < r; p++) begin
                if(store_pkts[p].valid && !store_can_proceed[p]) begin
                    store_can_proceed[r] = 1'b0;
                end
            end
        end
    end

    // ===== Generate bank requests =====
    always_comb begin
        bank_requests = '0;
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            bank_requests[`GET_BANK(load_addresses[r])][r] = load_valids[r] && load_way_available[r] && 
                                                            (read_hits[r] || (read_evict_dirty[r] && load_has_wb_space[r])) && 
                                                            !load_in_mshr[r];
        end
        for(int r = 0; r < `N_WAY; r++) begin
            // NEW: Don't request bank if store matches WB
            bank_requests[`GET_BANK(store_pkts[r].addr)][r + `N_LOAD_FU] = store_can_proceed[r] &&
                                                                            (write_hits[r] || write_evict_dirty[r]) &&
                                                                            !store_in_wb[r];
        end
    end

    // ===== Generate memory requests =====
    always_comb begin
        load_mem_requests = '0;
        store_mem_requests = '0;
        
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            load_mem_requests[r] = load_valids[r] && !read_hits[r] && mshr_write_space && 
                                (!read_evict_dirty[r] || ((load_has_wb_space[r] ) && bank_grants[`GET_BANK(load_addresses[r])][r])) && 
                                load_way_available[r] && !load_in_mshr[r] && !read_bankconf[r]; // && wb_port_grants[r + `N_LOAD_FU]
        end
        
        for(int r = 0; r < `N_WAY; r++) begin
            store_mem_requests[r] = store_can_proceed[r] && !write_hits[r] && !store_in_wb[r] &&
                                    (!write_evict_dirty[r] || (wb_port_grants[r] && wb_write_space));
        end
    end

    // ===== Arbitrate between loads, stores, and writebacks for memory port =====
    always_comb begin
        load_mem_grant = 0;
        store_mem_grant = 0;
        wb_mem_grant = 0;
        granted_load_idx = 0;
        granted_store_idx = 0;
        read_to_mem_sel = '0;

        for(int r = 0; r < `N_LOAD_FU; r++) begin
            if(load_mem_requests[r] && !load_mem_grant) begin
                load_mem_grant = 1;
                granted_load_idx = r;
                read_to_mem_sel[r] = 1'b1;
            end
        end
        
        if(!load_mem_grant) begin
            for(int r = 0; r < `N_WAY; r++) begin
                if(store_mem_requests[r] && !store_mem_grant) begin
                    store_mem_grant = 1;
                    granted_store_idx = r;
                end
            end
        end
        
        if(!load_mem_grant && !store_mem_grant && wb_ready_to_issue) begin
            wb_mem_grant = 1;
        end
    end

    // ===== Track which operations will capture evicted data =====
    always_comb begin
        load_captures_evict_data = '0;
        store_captures_evict_data = '0;
        
        for(int b = 0; b < `NUM_BANKS; b++) begin
            for(int r = 0; r < `N_LOAD_FU; r++) begin // could get rid of the outer loop
                if(bank_grants[b][r] && read_evict_dirty[r] && !load_in_mshr[r]) begin
                    load_captures_evict_data[r] = 1;
                end
            end
            
            for(int r = 0; r < `N_WAY; r++) begin
                if(bank_grants[b][r + `N_LOAD_FU] && write_evict_dirty[r] && !store_in_mshr[r]) begin
                    store_captures_evict_data[r] = 1;
                end
            end
        end
    end

    // ===== Prepare WB queue write data based on grant =====
    always_comb begin
        wb_write_valid = 1'b0;
        wb_write_data = '0;
        
        // Check store grants
        for(int r = 0; r < `N_WAY; r++) begin
            if(wb_port_grants[r]) begin
                wb_write_valid = 1'b1;
                wb_write_data.addr = store_evict_addr[r];
                wb_write_data.data = bank_read_data[store_bank_id[r]];
            end
        end
        
        // Check load grants
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            if(wb_port_grants[`N_WAY + r]) begin
                wb_write_valid = 1'b1;
                wb_write_data.addr = load_evict_addr[r];
                wb_write_data.data = bank_read_data[load_bank_id[r]];
            end
        end
    end

    // ===== Bank read/write control =====
    always_comb begin : MATCHED_STUFF
        MSHR_ENTRY matched;
        MEM_BLOCK merged_data;
        
        merged_data = '0;
        bank_read_addresses = '0;
        bank_write_addresses = '0;
        bank_write_enable = '0;
        bank_write_data = '0;
        read_data = '0;
        read_bankconf = '0;
        store_accepted = '0;
        load_wait_data = '0;
        load_wait_done = '0;
        matched = '0;
        
        // NEW: Start with passthrough
        wb_mem_in = wb_mem;
        
        // Handle responses from memory
        if(mshr_match_found) begin
            matched = mshr_mem[mshr_match_idx];
            
            if(!matched.is_store) begin
                bank_write_addresses[matched.bank_id] = matched.cache_index;
                bank_write_enable[matched.bank_id] = 1'b1;
                bank_write_data[matched.bank_id] = Dmem2proc_data;
                load_wait_data = Dmem2proc_data.word_level[matched.addr[2]];
                load_wait_done = 1'b1;
            end else begin
                merged_data = Dmem2proc_data;
                
                case(matched.store_size)
                    BYTE: begin
                        case(matched.addr[2:0])
                            3'h0: merged_data[7:0]   = matched.store_data[7:0];
                            3'h1: merged_data[15:8]  = matched.store_data[7:0];
                            3'h2: merged_data[23:16] = matched.store_data[7:0];
                            3'h3: merged_data[31:24] = matched.store_data[7:0];
                            3'h4: merged_data[39:32] = matched.store_data[7:0];
                            3'h5: merged_data[47:40] = matched.store_data[7:0];
                            3'h6: merged_data[55:48] = matched.store_data[7:0];
                            3'h7: merged_data[63:56] = matched.store_data[7:0];
                        endcase
                    end
                    HALF: begin
                        case(matched.addr[2:1])
                            2'h0: merged_data[15:0]  = matched.store_data[15:0];
                            2'h1: merged_data[31:16] = matched.store_data[15:0];
                            2'h2: merged_data[47:32] = matched.store_data[15:0];
                            2'h3: merged_data[63:48] = matched.store_data[15:0];
                        endcase
                    end
                    WORD: begin
                        if(matched.addr[2]) merged_data[63:32] = matched.store_data;
                        else                merged_data[31:0]  = matched.store_data;
                    end
                endcase
                
                bank_write_addresses[matched.bank_id] = matched.cache_index;
                bank_write_enable[matched.bank_id] = 1'b1;
                bank_write_data[matched.bank_id] = merged_data;
            end
        end
        
        // Process granted bank accesses
        for(int b = 0; b < `NUM_BANKS; b++) begin
            for(int r = 0; r < `N_LOAD_FU; r++) begin
                if(bank_grants[b][r]) begin
                    bank_read_addresses[b] = load_raddr[r];
                    
                    if(read_hits[r]) begin
                        read_data[r] = bank_read_data[b].word_level[load_addresses[r][2]];
                    end
                end
            end
            
            for(int r = 0; r < `N_WAY; r++) begin
                MEM_BLOCK merged_data;
                if(bank_grants[b][r + `N_LOAD_FU]) begin
                    bank_read_addresses[b] = store_waddr[r];
                    
                    if(write_hits[r] && (!mshr_match_found || mshr_mem[mshr_match_idx].bank_id != b)) begin
                        bank_write_addresses[b] = store_waddr[r];
                        bank_write_enable[b] = 1'b1;
                        store_accepted[r] = 1'b1;
                        
                        merged_data = bank_read_data[b];
                        case(store_pkts[r].size)
                            BYTE: begin
                                case(store_pkts[r].addr[2:0])
                                    3'h0: merged_data[7:0]   = store_pkts[r].data[7:0];
                                    3'h1: merged_data[15:8]  = store_pkts[r].data[7:0];
                                    3'h2: merged_data[23:16] = store_pkts[r].data[7:0];
                                    3'h3: merged_data[31:24] = store_pkts[r].data[7:0];
                                    3'h4: merged_data[39:32] = store_pkts[r].data[7:0];
                                    3'h5: merged_data[47:40] = store_pkts[r].data[7:0];
                                    3'h6: merged_data[55:48] = store_pkts[r].data[7:0];
                                    3'h7: merged_data[63:56] = store_pkts[r].data[7:0];
                                endcase
                            end
                            HALF: begin
                                case(store_pkts[r].addr[2:1])
                                    2'h0: merged_data[15:0]  = store_pkts[r].data[15:0];
                                    2'h1: merged_data[31:16] = store_pkts[r].data[15:0];
                                    2'h2: merged_data[47:32] = store_pkts[r].data[15:0];
                                    2'h3: merged_data[63:48] = store_pkts[r].data[15:0];
                                endcase
                            end
                            WORD: begin
                                if(store_pkts[r].addr[2]) merged_data[63:32] = store_pkts[r].data;
                                else                      merged_data[31:0]  = store_pkts[r].data;
                            end
                        endcase
                        
                        bank_write_data[b] = merged_data;
                    end
                end else if(store_mem_grant && granted_store_idx == r) begin
                    store_accepted[r] = 1'b1;
                end
            end
        end
        
        // NEW: Handle stores that match WB buffer
        for(int r = 0; r < `N_WAY; r++) begin
            MEM_BLOCK merged_data;
            if(store_can_proceed[r] && store_in_wb[r]) begin
                // Accept the store
                store_accepted[r] = 1'b1;
                
                // Update the WB entry
                merged_data = wb_mem[store_wb_match_idx[r]].data;
                case(store_pkts[r].size)
                    BYTE: begin
                        case(store_pkts[r].addr[2:0])
                            3'h0: merged_data[7:0]   = store_pkts[r].data[7:0];
                            3'h1: merged_data[15:8]  = store_pkts[r].data[7:0];
                            3'h2: merged_data[23:16] = store_pkts[r].data[7:0];
                            3'h3: merged_data[31:24] = store_pkts[r].data[7:0];
                            3'h4: merged_data[39:32] = store_pkts[r].data[7:0];
                            3'h5: merged_data[47:40] = store_pkts[r].data[7:0];
                            3'h6: merged_data[55:48] = store_pkts[r].data[7:0];
                            3'h7: merged_data[63:56] = store_pkts[r].data[7:0];
                        endcase
                    end
                    HALF: begin
                        case(store_pkts[r].addr[2:1])
                            2'h0: merged_data[15:0]  = store_pkts[r].data[15:0];
                            2'h1: merged_data[31:16] = store_pkts[r].data[15:0];
                            2'h2: merged_data[47:32] = store_pkts[r].data[15:0];
                            2'h3: merged_data[63:48] = store_pkts[r].data[15:0];
                        endcase
                    end
                    WORD: begin
                        if(store_pkts[r].addr[2]) merged_data[63:32] = store_pkts[r].data;
                        else                      merged_data[31:0]  = store_pkts[r].data;
                    end
                endcase
                wb_mem_in[store_wb_match_idx[r]].data = merged_data;
            end
        end
        
        // Bank conflict detection
        for(int r = 0; r < `N_LOAD_FU; r++) begin
            // Block loads that miss and match WB
            read_bankconf[r] = (bank_requests[load_bank_id[r]][r] && !bank_grants[load_bank_id[r]][r]) || 
                            (read_evict_dirty[r] && (!load_has_wb_space[r] || !wb_port_grants[`N_WAY + r])) || 
                            (!read_hits[r] && !mshr_write_space) ||
                            load_in_mshr[r] || (!read_hits[r] && load_in_wb[r]);
        end
    end

    // ===== Memory interface =====
    always_comb begin
        proc2Dmem_command = MEM_NONE;
        proc2Dmem_addr = '0;
        proc2Dmem_data = '0;
        
        if(load_mem_grant) begin
            proc2Dmem_command = MEM_LOAD;
            proc2Dmem_addr = {load_addresses[granted_load_idx][31:3], 3'b0};
        end else if(store_mem_grant) begin
            proc2Dmem_command = MEM_LOAD;
            proc2Dmem_addr = {store_pkts[granted_store_idx].addr[31:3], 3'b0};
        end else if(wb_mem_grant && wb_read_valid) begin
            proc2Dmem_command = MEM_STORE;
            proc2Dmem_addr = wb_read_data.addr;
            proc2Dmem_data = wb_read_data.data;
        end

        for (int i = 0; i < `N_WAY; i++) begin
            MEM_BLOCK merged_data;
            if ((proc2Dmem_addr[15:3] == store_pkts[i].addr[15:3]) && store_pkts[i].valid) begin
                merged_data = proc2Dmem_data;
                case(store_pkts[i].size)
                    BYTE: begin
                        case(store_pkts[i].addr[2:0])
                            3'h0: merged_data[7:0]   = store_pkts[i].data[7:0];
                            3'h1: merged_data[15:8]  = store_pkts[i].data[7:0];
                            3'h2: merged_data[23:16] = store_pkts[i].data[7:0];
                            3'h3: merged_data[31:24] = store_pkts[i].data[7:0];
                            3'h4: merged_data[39:32] = store_pkts[i].data[7:0];
                            3'h5: merged_data[47:40] = store_pkts[i].data[7:0];
                            3'h6: merged_data[55:48] = store_pkts[i].data[7:0];
                            3'h7: merged_data[63:56] = store_pkts[i].data[7:0];
                        endcase
                    end
                    HALF: begin
                        case(store_pkts[i].addr[2:1])
                            2'h0: merged_data[15:0]  = store_pkts[i].data[15:0];
                            2'h1: merged_data[31:16] = store_pkts[i].data[15:0];
                            2'h2: merged_data[47:32] = store_pkts[i].data[15:0];
                            2'h3: merged_data[63:48] = store_pkts[i].data[15:0];
                        endcase
                    end
                    WORD: begin
                        if(store_pkts[i].addr[2]) merged_data[63:32] = store_pkts[i].data;
                        else                      merged_data[31:0]  = store_pkts[i].data;
                    end
                endcase
                proc2Dmem_data = merged_data;
                //$display("FW_DATA:%0h", proc2Dmem_data);
            end
        end
    end

    // ===== Prepare MSHR queue write data =====
    always_comb begin
        mshr_write_valid = (load_mem_grant || store_mem_grant) && Dmem2proc_transaction_tag != 0;

        if(load_mem_grant) begin
            mshr_write_data.is_store = 1'b0;
            mshr_write_data.mem_tag = Dmem2proc_transaction_tag;
            mshr_write_data.addr = load_addresses[granted_load_idx];
            mshr_write_data.cache_index = load_raddr[granted_load_idx];
            mshr_write_data.bank_id = load_bank_id[granted_load_idx];
            mshr_write_data.req_id = granted_load_idx;
            mshr_write_data.store_data = '0;
            mshr_write_data.store_size = DOUBLE;
        end else begin
            mshr_write_data.is_store = 1'b1;
            mshr_write_data.mem_tag = Dmem2proc_transaction_tag;
            mshr_write_data.addr = store_pkts[granted_store_idx].addr;
            mshr_write_data.cache_index = store_waddr[granted_store_idx];
            mshr_write_data.bank_id = store_bank_id[granted_store_idx];
            mshr_write_data.req_id = granted_store_idx;
            mshr_write_data.store_data = store_pkts[granted_store_idx].data;
            mshr_write_data.store_size = store_pkts[granted_store_idx].size;
        end
    end

    // ===== WB queue read control =====
    always_comb begin
        wb_read_accept = wb_mem_grant && Dmem2proc_transaction_tag != 0;
    end

    generate
        for(genvar i = 0; i < `NUM_BANKS; i++) begin : bank_gen
            psel_gen #(
                .WIDTH(`N_LOAD_FU + `N_WAY),
                .REQS(1)
            ) bank_psel (
                .req(bank_requests[i]),
                .gnt(bank_grants[i]),
                .empty()
            );
            
            memDP #(
                .WIDTH($bits(MEM_BLOCK)),
                .DEPTH(`LINES_PER_BANK),
                .READ_PORTS(1),
                .BYPASS_EN(0)
            ) bank (
                .clock(clock),
                .reset(reset),
                .re(1'b1),
                .raddr(bank_read_addresses[i]),
                .rdata(bank_read_data[i]),

                .memDataOut(cacheData[i]),

                .we(bank_write_enable[i]),
                .waddr(bank_write_addresses[i]),
                .wdata(bank_write_data[i])
            );
        end
        
        // Single WB port priority selector
        psel_gen #(
            .WIDTH(`N_LOAD_FU + `N_WAY),
            .REQS(1)
        ) wb_psel (
            .req(wb_port_requests),
            .gnt(wb_port_grants),
            .empty()
        );
    endgenerate

    // ===== Sequential logic =====
    always_ff @(posedge clock) begin
        if (reset) begin
            tags <= '0;
            last_tag <= 0;
        end else begin
            last_tag <= Dmem2proc_transaction_tag;
            
            if(mshr_match_found) begin
                MSHR_ENTRY matched;
                matched = mshr_mem[mshr_match_idx];
                
                tags[matched.bank_id][`GET_SET(matched.addr)][matched.cache_index[`D_CACHE_WAY_BITS-1:0]].tags 
                    <= `GET_TAG(matched.addr);
                tags[matched.bank_id][`GET_SET(matched.addr)][matched.cache_index[`D_CACHE_WAY_BITS-1:0]].valid 
                    <= 1'b1;
                tags[matched.bank_id][`GET_SET(matched.addr)][matched.cache_index[`D_CACHE_WAY_BITS-1:0]].dirty 
                    <= matched.is_store;
                tags[matched.bank_id][`GET_SET(matched.addr)][matched.cache_index[`D_CACHE_WAY_BITS-1:0]].evicting 
                    <= 1'b0;
            end
            
            if(load_mem_grant && Dmem2proc_transaction_tag != 0) begin
                tags[load_bank_id[granted_load_idx]][`GET_SET(load_addresses[granted_load_idx])][load_evict_way[granted_load_idx]].evicting <= 1'b1;
            end
            
            if(store_mem_grant && Dmem2proc_transaction_tag != 0) begin
                tags[store_bank_id[granted_store_idx]][`GET_SET(store_pkts[granted_store_idx].addr)][store_evict_way[granted_store_idx]].evicting <= 1'b1;
            end
            
            for(int r = 0; r < `N_WAY; r++) begin
                if(store_accepted[r] && write_hits[r]) begin
                    tags[store_bank_id[r]][`GET_SET(store_pkts[r].addr)][store_waddr[r][`D_CACHE_WAY_BITS-1:0]].dirty <= 1'b1;
                end
            end
        end
    end
endmodule

module lfsr #(parameter WIDTH = `D_CACHE_WAY_BITS) (
    input clock,
    input reset,
    output logic [WIDTH-1:0] random
);
    logic [31:0] lfsr;
    logic feedback;

    always_ff @(posedge clock) begin
        if (reset) begin
            lfsr <= 32'hACE1;
        end else begin
            feedback = lfsr[0];
            lfsr     <= { lfsr[31:1], ^(lfsr & 32'h00400006) };
        end
    end
    assign random = lfsr % (1 << WIDTH);
endmodule