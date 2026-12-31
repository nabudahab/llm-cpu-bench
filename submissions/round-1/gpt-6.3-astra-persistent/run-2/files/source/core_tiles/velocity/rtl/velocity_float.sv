`include "velocity_float_pkg.vh"

// F/D arithmetic on clk with asynchronous active-low n_rst. A valid, ready
// pair accepts one instruction with raw floating-point sources, integer
// operand and resolved rm. Results and flags complete in issue order with
// the original register number. Drain before reading or writing fcsr.
// Present insn before testing ready. Divide and square root reserve a
// future rounder slot. Younger operations can use the following slots.
// With pair_ready, a non-iterative operation can start next cycle.
// Announce a destination three cycles before complete. launch_release
// names insn's destination. release_fp names release_rd, with the
// same register decoded as a one-hot release_mask for issue. short_slot
// predicts launch_release before classifying the operand values.
// LOW_LATENCY lets standalone double operations reuse the fused
// multiplier and enter rounding ahead of the full addition pipeline.
// It also selects three-bit quotient digits for both FP precisions
// and an early single-precision fused multiply-add. Single operations
// with bounded normalization can announce their destination at acceptance.
module velocity_float #(
    parameter bit LOW_LATENCY = 1'b1
) (
    input logic clk,
    input logic n_rst,
    input logic valid,
    output logic ready,
    output logic pair_ready,
    input logic [31:0] insn,
    input logic [31:0] operand,
    input logic [2:0] rm,
    input logic [63:0] a,
    input logic [63:0] b,
    input logic [63:0] c,
    output logic short_slot,
    output logic launch_release,
    output logic release_fp,
    output logic [4:0] release_rd,
    output logic [31:0] release_mask,
    output logic complete,
    output logic [4:0] destination,
    output logic to_int,
    output logic [63:0] result,
    output logic [4:0] flags
);
    import velocity_float_pkg::*;
    localparam logic [4:0] FADD = 0;
    localparam logic [4:0] FSUB = 1;
    localparam logic [4:0] FMUL = 2;
    localparam logic [4:0] FDIV = 3;
    localparam logic [4:0] FCVT_FORMAT = 8;
    localparam logic [4:0] FSQRT = 11;
    localparam logic [4:0] FCVT_TO_INT = 24;
    localparam logic [4:0] FCVT_FROM_INT = 26;
    typedef struct packed {
        number_t x;
        number_t y;
        number_t z;
        control_t op;
        logic divide;
        logic root;
    } request_t;

    logic accept;
    logic [4:0] occupied_tail;
    logic iterative_request;
    logic iterative_busy;
    logic [4:0] steps;
    logic [2:0] occupied;
    logic [31:0] word;
    logic [31:0] integer_source;
    logic [2:0] mode;
    float_t first;
    float_t second;
    float_t third;
    logic fused;
    logic [4:0] function_id;
    logic add;
    logic convert;
    logic product_sign;
    logic negate_addend;
    logic from_wide;
    logic int_negative;
    logic [31:0] int_magnitude;
    number_t fa;
    number_t fb;
    number_t fc;
    number_t one;
    request_t decoded;
    request_t raw;
    request_t normalized;
    logic [5:0] x_shift;
    logic [5:0] y_shift;
    logic [5:0] z_shift;
    logic invalid_product;
    logic opposite_infinities;
    logic any_nan;
    logic any_signaling;
    control_t checked;
    normalized_t sum;
    normalized_t quotient;
    logic sum_done;
    logic div_done;
    logic issue_single;
    logic issue_long;
    logic issue_conversion;
    logic issue_double;
    logic [5:0] direct;
    normalized_t standalone;
    logic [2:0] converting;
    normalized_t rounded_input;
    logic [10:0] long_pending;
    logic fourth_free;
    logic round_valid;
    logic short_free;
    logic expedite;
    logic normal_range;
    logic fused_range;
    logic narrow_fused;
    logic narrow_add;
    logic short_format;
    binary32_t narrow_x;
    binary32_t narrow_y;
    binary32_t narrow_z;
    control_t narrow_op;
    logic single_done;
    logic single_release;
    logic [4:0] single_rd;
    logic [4:0] single_dest;
    float_t single_result;
    flags_t single_flags;
    logic long_done;
    logic long_release;
    logic [4:0] long_rd;
    logic [4:0] long_dest;
    float_t long_result;
    flags_t long_flags;
    logic long_int;

    // The first three stages prepare the operands. The final digit
    // takes one more edge to reach the rounder. A full multiply-add
    // reaches it on edge 12, so reserve the equivalent launch at
    // steps + 4 - 12. Fill the history through that edge to interlock
    // shorter operations with the same schedule as a multiply-add.
    assign iterative_request = insn[4] && (insn[31:27] inside {FDIV, FSQRT});
    assign steps = divide_steps(insn[25], LOW_LATENCY && insn[31:27] == FDIV);
    assign ready = occupied_tail == 0 && !(iterative_request && iterative_busy && !div_done);
    // Even a stalled load can wait for an arbitrarily late response
    // after this grant. No younger divide can pass it in retirement.
    assign pair_ready = occupied_tail == 0 && !iterative_request;
    assign accept = valid && ready;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            occupied <= 0;
            long_pending <= 0;
            converting <= 0;
            direct <= 0;
            occupied_tail <= 0;
            iterative_busy <= 0;
        end
        else begin
            occupied <= {occupied[1:0], accept && !issue_single && !issue_double};
            direct <= {direct[4:0], issue_double};
            converting <= {converting[1:0], issue_conversion};
            long_pending <= {long_pending[9:0], occupied_tail != 0 ||
                (accept && !issue_single && !issue_conversion && !issue_double)};
            if (accept && iterative_request) begin
                occupied_tail <= steps - 5'd8;
                iterative_busy <= 1'b1;
            end
            else begin
                if (occupied_tail != 0) begin
                    occupied_tail <= occupied_tail - 1'b1;
                end
                if (div_done) begin
                    iterative_busy <= 1'b0;
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        if (accept) begin
            word <= insn;
            mode <= rm;
            integer_source <= operand;
            first <= a;
            second <= b;
            third <= c;
        end
    end

    assign fused = !word[4]; // The four fused opcodes have bit 4 clear.
    assign function_id = word[31:27];
    assign add = !fused && (function_id == FADD || function_id == FSUB);
    assign convert = !fused && (function_id inside {FCVT_FORMAT, FCVT_TO_INT, FCVT_FROM_INT});
    assign from_wide = !fused && function_id == FCVT_FORMAT ? word[20] : word[25];
    assign int_negative = integer_source[31] && !word[20];
    assign int_magnitude = int_negative ? -integer_source : integer_source;
    assign fa = unpack_value(first, from_wide);
    assign fb = unpack_value(second, word[25]);
    assign fc = unpack_value(third, word[25]);
    assign one = unpack_value(64'h3ff0_0000_0000_0000, 1'b1); // exact 1.0
    assign negate_addend = fused ? word[2] : function_id == FSUB;

    // Map addition to a*1+b and conversions to a*1. For multiplication
    // and conversion the absent addend is zero with the product's sign.
    always_comb begin
        decoded = '0;
        decoded.x = fa;
        decoded.y = fb;
        decoded.divide = !fused && function_id == FDIV;
        decoded.root = !fused && function_id == FSQRT;
        decoded.op.rd = word[11:7];
        decoded.op.rm = mode;
        decoded.op.wide = word[25];
        decoded.op.to_int = !fused && function_id == FCVT_TO_INT;
        decoded.op.unsigned_int = word[20];
        if (!fused && function_id == FCVT_FROM_INT) begin
            decoded.x = '0;
            decoded.x.sign = int_negative;
            decoded.x.zero = int_magnitude == 0;
            decoded.x.exp = 31;
            decoded.x.sig = {int_magnitude, 21'd0};
        end
        if (add || convert || decoded.root) begin
            decoded.y = one;
        end
        product_sign = decoded.x.sign ^ decoded.y.sign ^ (fused && word[3]);
        decoded.op.sign = product_sign;
        if (fused || add) begin
            decoded.z = fused ? fc : fb;
            decoded.z.sign = (fused ? fc.sign : fb.sign) ^ negate_addend;
        end
        else begin
            decoded.z.zero = 1'b1;
            decoded.z.sign = product_sign;
        end
    end
    always_ff @(posedge clk) begin
        raw <= decoded;
        x_shift <= leading56({decoded.x.sig, 3'd0});
        y_shift <= leading56({decoded.y.sig, 3'd0});
        z_shift <= leading56({decoded.z.sig, 3'd0});
    end

    assign any_nan = raw.x.nan || raw.y.nan || raw.z.nan;
    assign any_signaling = raw.x.signaling || raw.y.signaling || raw.z.signaling;
    assign invalid_product = (raw.x.inf && raw.y.zero) || (raw.y.inf && raw.x.zero);
    assign opposite_infinities = (raw.x.inf || raw.y.inf) && raw.z.inf &&
        raw.z.sign != raw.op.sign && !any_nan;

    always_comb begin
        checked = raw.op;
        if (raw.op.to_int) begin
            // Negative NaNs also clip to the positive integer limit.
            checked.sign = raw.x.sign && !raw.x.nan;
            if (raw.x.nan || raw.x.inf) begin
                checked.special = INVALID_INT;
            end
        end
        else if (raw.root) begin
            checked.invalid = any_signaling || (raw.x.sign && !raw.x.zero && !raw.x.nan);
            if (any_nan || checked.invalid) begin
                checked.special = QUIET_NAN;
            end
            else if (raw.x.inf) begin
                checked.special = INFINITY_VALUE;
            end
            else if (raw.x.zero) begin
                checked.special = ZERO_VALUE;
            end
        end
        else if (raw.divide) begin
            checked.invalid = any_signaling || (raw.x.zero && raw.y.zero) || (raw.x.inf && raw.y.inf);
            if (any_nan || checked.invalid) begin
                checked.special = QUIET_NAN;
            end
            else if (raw.x.inf || raw.y.zero) begin
                checked.special = INFINITY_VALUE;
                checked.div_zero = raw.y.zero && !raw.x.inf;
            end
            else if (raw.y.inf || raw.x.zero) begin
                checked.special = ZERO_VALUE;
            end
        end
        else begin
            // Infinity times zero raises NV even with a quiet NaN addend.
            checked.invalid = any_signaling || invalid_product || opposite_infinities;
            if (any_nan || checked.invalid) begin
                checked.special = QUIET_NAN;
            end
            else if (raw.x.inf || raw.y.inf || raw.z.inf) begin
                checked.special = INFINITY_VALUE;
                if (raw.z.inf) begin
                    checked.sign = raw.z.sign;
                end
            end
        end
    end

    function automatic number_t normalize(input number_t value, input logic [5:0] shift);
        number_t n;
        n = value;
        n.exp = value.exp - $signed({7'd0, shift});
        n.sig = value.sig << shift;
        return n;
    endfunction
    always_ff @(posedge clk) begin
        normalized.x <= normalize(raw.x, x_shift);
        normalized.y <= normalize(raw.y, y_shift);
        normalized.z <= normalize(raw.z, z_shift);
        normalized.op <= checked;
        normalized.root <= raw.root;
        normalized.divide <= raw.divide;
    end

    // Bypass classification and normalization for boxed single-precision
    // normals and zeros. Subnormals, infinities and NaNs take the general
    // path, which also handles malformed boxes and signaling exceptions.
    function automatic logic direct_operand(input float_t bits);
        return (&bits[63:32]) && !(&bits[30:23]) && (|bits[30:23] || bits[22:0] == 0);
    endfunction

    assign narrow_fused = !insn[4];
    assign narrow_add = !narrow_fused && (insn[31:27] inside {FADD, FSUB});
    assign short_format = !insn[25] && (narrow_fused || narrow_add || insn[31:27] == FMUL) &&
        direct_operand(a) && direct_operand(b) && (!narrow_fused || direct_operand(c));
    always_comb begin
        narrow_x = a[31:0];
        narrow_y = narrow_add ? 32'h3f80_0000 : b[31:0]; // exact 1.0
        narrow_op = '0;
        narrow_op.rd = insn[11:7];
        narrow_op.rm = rm;
        narrow_op.sign = narrow_x.sign ^ narrow_y.sign ^ (narrow_fused && insn[3]);
        narrow_z = '0;
        narrow_z.sign = narrow_op.sign;
        if (narrow_fused) begin
            narrow_z = c[31:0];
            narrow_z.sign = c[31] ^ insn[2];
        end
        else if (narrow_add) begin
            narrow_z = b[31:0];
            narrow_z.sign = b[31] ^ insn[27];
        end
    end

    // Standalone double operations reach the rounder after six edges.
    // The first stage has unpacked operands. Align with three rounding
    // bits. Subnormals use the minimum normal exponent with a zero
    // hidden bit, so the adder can also accept them directly.
    logic [11:0] exponent_a;
    logic [11:0] exponent_b;
    logic [11:0] distance_a;
    logic [11:0] distance_b;
    logic [11:0] distance;
    logic swap;
    logic [5:0] right_count;
    typedef struct packed {
        logic multiply;
        logic subtract;
        logic negative;
        exponent_t top;
    } double_stage_t;
    double_stage_t meta[4];
    logic [55:0] larger;
    logic [55:0] smaller;
    logic [55:0] right;
    logic [55:0] lost;
    logic [55:0] aligned;
    logic [55:0] fixed_term;
    logic [56:0] total;
    logic [56:0] reverse;
    logic [56:0] magnitude;
    logic borrow;
    logic [56:0] absolute;
    logic [5:0] leading;
    control_t add_op;
    control_t magnitude_op;
    logic result_sign;
    logic [55:0] shifted;
    logic [105:0] product;
    number_t multiplier_a;
    number_t multiplier_b;

    assign exponent_a = first[62:52] == 0 ? 12'd1 : {1'b0, first[62:52]};
    assign exponent_b = second[62:52] == 0 ? 12'd1 : {1'b0, second[62:52]};
    assign distance_a = exponent_a - exponent_b;
    assign distance_b = exponent_b - exponent_a;
    assign swap = distance_a[11];
    assign distance = swap ? distance_b : distance_a;

    always_ff @(posedge clk) begin
        meta[0].multiply <= !add;
        meta[0].negative <= add && swap ? decoded.z.sign : decoded.op.sign;
        meta[0].subtract <= add && (decoded.x.sign != decoded.z.sign);
        meta[0].top <= add ? (swap ? decoded.z.exp : decoded.x.exp) :
            decoded.x.exp + decoded.y.exp;
        for (int i = 1; i < 4; i++) begin
            meta[i] <= meta[i-1];
        end
        larger <= {swap ? decoded.z.sig : decoded.x.sig, 3'b000};
        smaller <= {swap ? decoded.x.sig : decoded.z.sig, 3'b000};
        right_count <= |distance[11:6] ? 6'd63 : distance[5:0];
    end

    // Cancellation by more than one bit requires a distance of zero
    // or one, for which alignment preserves the entire smaller operand.
    assign right = smaller >> right_count;
    assign lost = smaller & ~(56'hff_ffff_ffff_ffff << right_count);
    always_ff @(posedge clk) begin
        aligned <= {right[55:1], right[0] || (|lost)};
        fixed_term <= larger;
        total <= {1'b0, fixed_term} + ({1'b0, aligned} ^ {57{meta[1].subtract}}) +
            57'(meta[1].subtract);
        reverse <= {1'b0, aligned} - {1'b0, fixed_term};
        add_op <= normalized.op;
    end

    assign borrow = meta[2].subtract && total[56];
    assign absolute = borrow ? reverse : total;
    always_ff @(posedge clk) begin
        magnitude <= absolute;
        magnitude_op <= add_op;
        if (meta[2].subtract && total == 0) begin
            result_sign <= add_op.rm == RDN;
        end
        else begin
            result_sign <= meta[2].negative ^ borrow;
        end
        leading <= leading56(absolute[55:0]);
    end

    // A standalone multiply borrows the fused multiplier on the first
    // edge after acceptance. Both factors have their hidden bits. The
    // product arrives in time for the same normalization edge as the sum.
    always_comb begin
        multiplier_a = normalized.x;
        multiplier_b = normalized.y;
        if (direct[0]) begin
            multiplier_a.sig = {1'b1, first[51:0]};
            multiplier_b.sig = {1'b1, second[51:0]};
        end
    end
    assign shifted = magnitude[55:0] << leading;
    always_ff @(posedge clk) begin
        standalone.op <= magnitude_op;
        if (meta[3].multiply) begin
            standalone.sign <= meta[3].negative;
            standalone.exp <= meta[3].top + exponent_t'(product[105]);
            if (product[105]) begin
                standalone.fraction <= {product[105:51], |product[50:0]};
            end
            else begin
                standalone.fraction <= {product[104:50], |product[49:0]};
            end
        end
        else begin
            standalone.sign <= result_sign;
            if (magnitude[56]) begin
                standalone.exp <= meta[3].top + 13'sd1;
                standalone.fraction <= {magnitude[56:2], |magnitude[1:0]};
            end
            else begin
                standalone.exp <= meta[3].top - $signed({7'b0, leading});
                standalone.fraction <= shifted;
            end
        end
    end

    // A result can take a shorter path only when it still follows all
    // older results. The full path needs 15 stages, standalone doubles
    // need nine, conversions six, and singles five or four. The last
    // six long launches also cover every user of the first DSP stage.
    assign issue_double = LOW_LATENCY && accept && insn[4] && insn[25] &&
        (narrow_add || (insn[31:27] == FMUL && |a[62:52] && |b[62:52])) &&
        !(|long_pending[5:0]);

    // Conversions can skip all nine stages of multiplication and
    // addition. Keep completion order by sending a conversion through
    // those stages when an older result still occupies the path.
    assign issue_conversion = accept && insn[4] &&
        (insn[31:27] inside {FCVT_FORMAT, FCVT_TO_INT, FCVT_FROM_INT}) &&
        !(|long_pending[8:0]) && !(|direct[2:0]);
    // Reserve the fourth result slot even when a single could
    // finish in three cycles. An earlier result must exit first.
    assign fourth_free = !long_pending[10] && !converting[1] && !direct[4];
    assign issue_single = accept && short_format && !(|long_pending[9:0]) &&
        !(|direct[3:0]) && !converting[0] && (!LOW_LATENCY || fourth_free);
    assign issue_long = occupied[2] && !normalized.root && !normalized.divide && !converting[2];

    // An exponent of 32 or more leaves room for every cancellation
    // shift of a 24-bit significand. For a product the two biased
    // exponents need a sum of at least 128. Compare the high bits
    // only. The general path handles the remaining cases.
    assign normal_range = narrow_add ? (|a[30:28]) && (|b[30:28]) :
        a[30] || b[30] || (a[29] && b[29]);
    assign round_valid = div_done || sum_done || converting[2] || direct[5];
    // Predict conflicts for the next edge. A long operation also
    // occupies its release cycle. A direct result or conversion frees
    // its slot as soon as it enters the rounder.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            short_free <= 1'b1;
        end
        else begin
            short_free <= !(|long_pending) && !(|direct[4:0]) && !(|converting[1:0]) &&
                occupied_tail == 0 && (!accept || expedite);
        end
    end
    // Like-signed terms cannot cancel. Either a normal addend or a
    // product in the fast range guarantees a normal or zero result.
    assign fused_range = narrow_op.sign == narrow_z.sign && (normal_range || (|c[30:23]));
    assign short_slot = LOW_LATENCY && short_free && !insn[25] &&
        (!insn[4] || (insn[31:27] inside {FADD, FSUB, FMUL}));
    assign expedite = short_slot && issue_single && (narrow_fused ? fused_range : normal_range);
    assign launch_release = expedite;
    velocity_single #(.FUSE_EARLY(LOW_LATENCY)) narrow (
        .clk(clk), .n_rst(n_rst), .valid(issue_single),
        .addition(narrow_add), .fused(narrow_fused), .expedite(expedite),
        .op(narrow_op), .x(narrow_x), .y(narrow_y), .z(narrow_z),
        .release_fp(single_release), .release_rd(single_rd), .complete(single_done),
        .destination(single_dest), .result(single_result), .flags(single_flags)
    );

    velocity_madd accumulate (
        .clk(clk), .n_rst(n_rst), .valid(issue_long),
        .op(normalized.op), .x(multiplier_a), .y(multiplier_b), .z(normalized.z),
        .done(sum_done), .result(sum), .product(product)
    );

    velocity_root_divide #(.RADIX8(LOW_LATENCY)) iterative (
        .clk(clk), .n_rst(n_rst),
        .start(occupied[2] && (normalized.root || normalized.divide)),
        .square_root(normalized.root), .op(normalized.op),
        .ax(normalized.x.exp), .bx(normalized.y.exp),
        .a(normalized.x.sig), .b(normalized.y.sig),
        .done(div_done), .result(quotient)
    );

    always_comb begin
        rounded_input = div_done ? quotient : sum;
        if (direct[5]) begin
            rounded_input = standalone;
        end
        else if (converting[2]) begin
            rounded_input.op = normalized.op;
            rounded_input.exp = normalized.x.exp;
            rounded_input.sign = normalized.op.sign;
            rounded_input.fraction = {normalized.x.sig, 3'b000};
        end
    end

    velocity_round rounder (
        .clk(clk), .n_rst(n_rst), .valid(round_valid),
        .release_fp(long_release), .release_rd(long_rd),
        .number(rounded_input), .complete(long_done),
        .destination(long_dest), .to_int(long_int), .result(long_result), .flags(long_flags)
    );

    // Mirror the reservations next to issue. Each slot is indexed
    // by latency to release, three cycles before completion. Slot 2
    // drives the registered mask on the last edge. A four-cycle
    // single uses that edge directly and a three-cycle one announces
    // at launch. FCVT to integer uses the rounder without an FP write.
    typedef struct packed {
        logic writes_fp;
        logic [4:0] rd;
    } reservation_t;
    reservation_t schedule[2:12];
    reservation_t incoming;
    logic [4:0] iterative_rd;
    logic reserve_long;

    assign incoming.writes_fp = !(insn[4] && insn[31:27] == FCVT_TO_INT);
    assign incoming.rd = insn[11:7];
    assign reserve_long = accept && !issue_single && !issue_double && !issue_conversion;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 2; i <= 12; i++) begin
                schedule[i] <= '0;
            end
            iterative_rd <= '0;
            release_mask <= '0;
        end
        else begin
            for (int i = 2; i < 12; i++) begin
                schedule[i] <= schedule[i+1];
            end
            schedule[12] <= '0;
            if (reserve_long) begin
                if (iterative_request) begin
                    iterative_rd <= incoming.rd;
                end
                else begin
                    schedule[12] <= incoming;
                end
            end
            // On its final reserved launch, the divide has the same
            // distance to the rounder as an incoming multiply-add.
            if (occupied_tail == 1) begin
                schedule[12] <= {1'b1, iterative_rd};
            end
            if (issue_double) begin
                schedule[6] <= incoming;
            end
            if (issue_conversion) begin
                schedule[3] <= incoming;
            end
            if (!LOW_LATENCY && issue_single) begin
                schedule[2] <= incoming;
            end
            release_mask <= (schedule[2].writes_fp ? 32'd1 << schedule[2].rd : 0) |
                (LOW_LATENCY && issue_single && !expedite ? 32'd1 << incoming.rd : 0);
        end
    end
    assign release_fp = long_release || single_release;
    assign release_rd = single_release ? single_rd : long_rd;
    assign complete = long_done || single_done;
    assign destination = single_done ? single_dest : long_dest;
    assign to_int = long_done && long_int;
    assign result = single_done ? single_result : long_result;
    assign flags = single_done ? single_flags : long_flags;

`ifndef SYNTHESIS
    always @(posedge clk or negedge n_rst) begin
        if (n_rst) begin
            assert ($onehot0({sum_done, div_done, converting[2], direct[5]}));
            assert (!(direct[0] && issue_long));
            assert (!(long_release && single_release));
            if (LOW_LATENCY) begin
                assert (short_free == (!(|long_pending) && !(|direct) && !(|converting) &&
                    !div_done && !sum_done && !single_release));
            end
            assert (release_mask == (release_fp ? 32'd1 << release_rd : 0));
            assert (!(long_done && single_done));
        end
    end
`endif
endmodule
