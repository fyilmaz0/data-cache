`ifndef __DCACHE_DEFS_SVH__
`define __DCACHE_DEFS_SVH__

// Cache parameters
`define D_CACHE_SIZE 256        // Total cache size in bytes
`define D_CACHE_WAYS 4          // 4-way associative
`define NUM_BANKS 2             // 2 banks (power of 2)

// Derived parameters
`define DCACHE_LINES 32                              // Total lines = 256B / 8B per line
`define LINES_PER_BANK (`DCACHE_LINES / `NUM_BANKS) // 16 lines per bank
`define SETS_PER_BANK (`LINES_PER_BANK / `D_CACHE_WAYS) // 4 sets per bank

// Bit widths
`define BANK_BITS $clog2(`NUM_BANKS)                 // 1 bit
`define BANK_OFFSET $clog2(`SETS_PER_BANK)           // 2 bits (for set-within-bank)
`define D_CACHE_WAY_BITS $clog2(`D_CACHE_WAYS)       // 2 bits
`define BANK_ADDR_BITS $clog2(`LINES_PER_BANK)       // 4 bits (for indexing within bank)

// Address field extraction (from 16-bit address)
// Format: [TAG(10) | SET(2) | BANK(1) | OFFSET(3)]
`define GET_BANK(ADDR) ADDR[3+`BANK_BITS-1:3]                           // [3:3]
`define GET_SET(ADDR)  ADDR[3+`BANK_BITS+`BANK_OFFSET-1:3+`BANK_BITS]  // [5:4]
`define GET_TAG(ADDR)  ADDR[15:3+`BANK_BITS+`BANK_OFFSET]               // [15:6]

// Tag bits calculation: 16 - 3(offset) - 1(bank) - 2(set) = 10 bits
`define MB_TAG_BITS (13 - `BANK_OFFSET - `BANK_BITS)  // 10 bits

// MSHR and Writeback buffer sizes
`define MSHR_SIZE 4
`define WB_SIZE 4
`define WB_PORTS 3

// Type definitions
typedef logic [`BANK_ADDR_BITS-1:0] BANK_IDX;     // 4-bit index into bank memory
typedef logic [`BANK_OFFSET-1:0]    SET_IDX;      // 2-bit set index

typedef struct packed {
    logic [`MB_TAG_BITS-1:0] tags;     // 10-bit tag
    logic                    valid;    // Valid bit
    logic                    dirty;    // Dirty bit
    logic                    evicting; // Eviction in progress
} CACHE_TAG;

// MSHR entry - tracks outstanding memory requests (loads and stores)
typedef struct packed {
    logic is_store;
    MEM_TAG mem_tag;
    ADDR addr;
    BANK_IDX cache_index;
    logic [`BANK_BITS-1:0] bank_id;
    logic [$clog2(`N_LOAD_FU)-1:0] req_id;
    MEM_SIZE store_size;
    MEM_BLOCK store_data;
} MSHR_ENTRY;

// Writeback buffer entry - for dirty evictions
typedef struct packed {
    ADDR addr;
    MEM_BLOCK data;
} WB_ENTRY;

`endif