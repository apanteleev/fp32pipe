# SPDX-License-Identifier: MIT
# Copyright (c) 2011-2013, 2026 Alexey Panteleev

# Generates a pipelined UNSIGNED integer multiplier as a self-contained
# Verilog file (module mult_<A>x<B>, plus the two compressor cells it uses).
#
# The multiplier is built in three parts:
#   1. a full partial-product AND matrix (wire and_i_j = a[i] & b[j] at
#      bit weight i+j) -- no Booth recoding, no sign handling;
#   2. a Dadda compression tree of 3:2 (adder_3) and 2:1 (adder_2)
#      carry-save compressors that reduces the matrix, level by level,
#      until every column is exactly 2 rows high;
#   3. the final sum/carry resolution, written as  assign out = vec_0 + vec_1;
#      (a ripple-carry adder inferred from the + operator).
#
# Dadda's rule bounds each level: a column of height h may be reduced,
# with 3:2 compressors, to at most h/1.5 rows. generateLevels() computes
# that profile (e.g. 24 -> [19, 13, 9, 6, 4, 3, 2]: seven levels).
#
# Register levels (-r N) split the tree into pipeline stages:
#   -r 0       no registers at all (pure combinational multiplier);
#   -r 1       SPECIAL: one register level in the MIDDLE of the tree, and
#              the partial-sum rows vec_0/vec_1 stay plain wires (this is
#              how mult_24x24.v is made: 2 pipeline stages, 1 register level);
#   -r 2..     N-1 register levels in the middle of the tree, with the
#              final partial-sum rows (vec_0/vec_1) as the N-th register
#              level; the final adder producing out (vec_0 + vec_1) stays
#              combinational -- out itself is never registered.
# Positions are spread as evenly as possible through the tree with a
# Bresenham line-error (see generateCsaTree). The registers have no reset:
# the consumer pipeline flushes them with real data on the first enabled
# cycle.
#
# Naming in the generated file:
#   and_i_j          partial product a[i] & b[j];
#   w_<L>_<bit>_<n>  compressor output at tree level L, bit weight <bit>,
#                    the <n>-th result in that column;
#   <name>_r         the register capturing <name>;
#   vec_0 / vec_1    the two final rows, summed into out.
#
# Example:
#   python3 multiplier_gen.py -a 24 -b 24 -r 1 -o mult_24x24.v

import math
import sys

class Wire(object):
    # One Verilog signal in the generated file. `bit` is the wire's weight
    # in the product matrix (which column it belongs to); `width > 1` is
    # only used for the vec_0/vec_1 result vectors; `isReg` selects `reg`
    # (clocked, written in the always block) over `wire` (continuous assign).
    def __init__(self, name, bit, width = 1, isReg = False):
        self.name = name
        self.bit = bit
        self.width = width
        self.isReg = isReg


    def declaration(self):
        wireOrReg = "reg" if self.isReg else "wire"
        if self.width > 1:
            return "%s [%d:0] %s;\n" % (wireOrReg, self.width - 1, self.name)
        else:
            return "%s %s;\n" % (wireOrReg, self.name)

    def __str__(self):
        return self.name

    def __eq__(self, other):
        return isinstance(other, Wire) and self.name == other.name


class Instance(object):
    # One compressor cell instance: typename (adder_2 or adder_3) and its
    # port map (a/b[/c] inputs, l same-bit result, h next-bit carry).
    def __init__(self, typename, connectedWires):
        self.typename = typename
        self.connectedWires = connectedWires


class Assign(object):
    # One assignment: `<=` (in the always block) if dest is a reg,
    # continuous `assign` otherwise. destIndex selects one element of a
    # vector (the vec_0/vec_1 build-up); source may be a wire name or a
    # Verilog expression (e.g. "a[0] & b[0]").
    def __init__(self, dest, source, destIndex = None):
        assert isinstance(dest, Wire)
        self.dest = dest
        self.source = source
        self.destIndex = destIndex

    def code(self):
        indexer = "[%s]" % self.destIndex if self.destIndex is not None else ""
        if self.dest.isReg:
            return "%s%s <= %s;\n" % (self.dest.name, indexer, self.source)
        else:
            return "assign %s%s = %s;\n" % (self.dest.name, indexer, self.source)


def generateLevels(matrixHeight):
    # Dadda reduction profile for a matrix whose tallest column has
    # `matrixHeight` wires. Walk UP from the 2-row end: a level whose output
    # has h rows may accept at most floor(1.5 * h) input rows, so the chain
    # is 2, 3, 4, 6, 9, 13, 19, ... Reversed, levels[level] is the maximum
    # column height the matrix may have AFTER tree level `level`
    # (e.g. 24 -> [19, 13, 9, 6, 4, 3, 2]: seven levels, 24 -> ... -> 2).
    result = []
    maxrows = 2

    while matrixHeight > maxrows:
        result.append(maxrows)
        maxrows = int(math.floor(maxrows * 1.5))

    result.reverse()
    return result


def reduceLevel(level, requiredHeight, wiresByBit):
    # One tree level: compress the current matrix (wiresByBit[bitIndex] =
    # all wires of weight bitIndex) until every column has at most
    # `requiredHeight` wires, using 3:2 (adder_3) and 2:1 (adder_2)
    # compressors. Works column by column, low bit to high bit.
    #
    # Each compressor takes 2 or 3 wires of the current column and returns
    # one result to this column (port l) and one carry to the NEXT column
    # (port h), so every compressor used here adds one wire the next column
    # must absorb (tracked via carryBits).
    #
    # Compressor choice per step: a column exactly ONE row over the target
    # is fixed with a 2:1 (removes one row, lands exactly on target); two
    # or more rows over use a 3:2 (removes two rows per instance, so fewer
    # cells than a chain of 2:1s). The loop repeats until the column is
    # within the target, so it ends exactly at `requiredHeight`.
    #
    # Unconsumed input wires are prepended to the column's result list, so
    # the next level (which also consumes from the front) sees them first.
    # A carry into one column above the top creates a new top column.
    resultWires = [ [] for bitIndex in range(len(wiresByBit) + 1) ]
    resultInstances = []

    for bitIndex in range(len(wiresByBit)):
        carryBits = len(resultWires[bitIndex])
        sourceWires = wiresByBit[bitIndex][:]

        while True:
            bitsToReduce = len(sourceWires) + carryBits - requiredHeight

            if bitsToReduce <= 0:
                break

            # one row over the target -> 2:1; two or more -> 3:2
            bitsToReduce = max(2, min(3, bitsToReduce + 1))
            wiresToReduce = sourceWires[:bitsToReduce]
            del sourceWires[:bitsToReduce]
            
            sameBitResultWire = Wire("w_%d_%d_%d" % (level+1, bitIndex, len(resultWires[bitIndex])), bitIndex)
            nextBitResultWire = Wire("w_%d_%d_%d" % (level+1, bitIndex+1, len(resultWires[bitIndex+1])), bitIndex+1)
            portMap = {'a': wiresToReduce[0], 'b': wiresToReduce[1], 'l': sameBitResultWire, 'h': nextBitResultWire}
            if bitsToReduce == 3:
                portMap['c'] = wiresToReduce[2]
            adder = Instance("adder_%d" % bitsToReduce, portMap)

            resultWires[bitIndex].append(sameBitResultWire)
            resultWires[bitIndex+1].append(nextBitResultWire)
            resultInstances.append(adder)
            carryBits += 1

        # prepend unused wires to make them more probable to be used in the next level
        resultWires[bitIndex] = sourceWires + resultWires[bitIndex]

    # no carry extension => delete the empty bin
    if not len(resultWires[-1]):
        del resultWires[-1]

    return resultWires, resultInstances


def generateCsaTree(wires, registers):
    # Compress the partial-product wires (wires) down to the two-row
    # (vec_0, vec_1) result, placing `registers` register level(s) as
    # described in the layout notes below. Returns all wires, all
    # compressor instances and all assignments (order = declaration order;
    # duplicates are removed when the wires are printed).
    maxBit = max([wire.bit for wire in wires])
    wiresByBit = [ [ wire for wire in wires if wire.bit == bitIndex ] for bitIndex in range(maxBit+1) ]
    matrixHeight = max([ len(column) for column in wiresByBit ])
    levels = generateLevels(matrixHeight)

    assert registers <= len(levels)

    # Register layout:
    #   -r 0: no registers at all.
    #   -r 1: SPECIAL MODE - the single register level sits in the MIDDLE of
    #         the compression tree (the same Bresenham placement -r 2 uses)
    #         and the final partial-sum rows (vec_0/vec_1) stay plain wires.
    #         This balances the combinational logic on both sides of the one
    #         register instead of piling the whole tree before it.
    #   -r 2 and up: the classic layout - N-1 mid-tree register level(s)
    #         (Bresenham) plus vec_0/vec_1 as registers. The final adder
    #         (assign out = vec_0 + vec_1) and out itself are NOT registered.
    if registers == 1:
        # Special mode: one mid-tree register, partial sums unregistered
        # (the same placement as -r 2, minus the final register level).
        midTreeRegisters = 1
        partialSumsRegistered = False
    else:
        # -r 0: no registers; -r N: N-1 mid-tree registers (the partial
        # sums are the N-th register level).
        midTreeRegisters = max(registers - 1, 0)
        partialSumsRegistered = registers > 1

    allWires = wires[:]
    allInstances = []
    assignments = []
    # Spread the mid-tree register levels as evenly as possible using
    # Bresenham's line-drawing error: lineError drops by midTreeRegisters
    # after every level; whenever it goes negative, one register level is
    # placed there and lineError is refilled with len(levels). The net
    # effect is exactly midTreeRegisters levels across the whole tree.
    # Starting at len(levels) // 3 puts the first register about a third
    # of the way into the tree.
    lineError = len(levels) // 3

    for level in range(len(levels)):
        wiresByBit, resultInstances = reduceLevel(level, levels[level], wiresByBit)
        allWires += [ wire for column in wiresByBit for wire in column ]
        allInstances += resultInstances
        
        lineError -= midTreeRegisters
        print("Level %d, lineError %d" % (level, lineError), file=sys.stderr)
        if lineError < 0:
            # part of Bresenham's algorithm
            lineError += len(levels)
            print("Placing regs on level %d" % level, file=sys.stderr)
            # generate the registers for this level
            regsByBit = []
            for bitIndex in range(len(wiresByBit)):
                regs = []
                for wire in wiresByBit[bitIndex]:
                    reg = Wire(wire.name + "_r", bitIndex, isReg = True)
                    assignments.append(Assign(reg, wire))
                    regs.append(reg)
                    allWires.append(reg)

                regsByBit.append(regs)
            wiresByBit = regsByBit

    # check that the matrix indeed has 2 rows
    columnHeights = [ len(column) for column in wiresByBit ]
    assert max(columnHeights) == 2

    # The two rows become the vec_0 / vec_1 wires (registers when -r >= 2);
    # bits missing from a row (the top column often holds only one wire)
    # are tied to 0. The output file finishes with
    # `assign out = vec_0 + vec_1;`, a ripple-carry adder -- always
    # combinational -- that resolves the final sum/carry pair.
    for row in (0, 1):
        vector = Wire("vec_%d" % row, 0, len(wiresByBit), isReg = partialSumsRegistered)
        allWires.append(vector)
        for bitIndex in range(len(wiresByBit)):
            if len(wiresByBit[bitIndex]) > row:
                assignments.append(Assign(vector, wiresByBit[bitIndex][row].name, bitIndex))
            else:
                assignments.append(Assign(vector, "1'b0", bitIndex))

    return allWires, allInstances, assignments


def generateAndMatrix(nameA, widthA, nameB, widthB):
    # Build the partial-product matrix: one AND wire (and_i_j) per bit pair,
    # at weight i + j. `wires` is the flat input list for the compression
    # tree; `assignments` carries the `a[i] & b[j]` expressions.
    wires = []
    assignments = []
    for bitA in range(widthA):
        for bitB in range(widthB):
            wire = Wire("and_%d_%d" % (bitA, bitB), bitA + bitB)
            assignment = Assign(wire, "%s[%d] & %s[%d]" % (nameA, bitA, nameB, bitB))
            wires.append(wire)
            assignments.append(assignment)

    return wires, assignments


def generateMultiplier(nameA, widthA, nameB, widthB, registers):
    # Whole multiplier: AND matrix + Dadda compression (+ register levels).
    # Returns (all wires, compressor instances, all assignments).
    andWires, andAssignments = generateAndMatrix(nameA, widthA, nameB, widthB)
    csaWires, csaInstances, csaAssignments = generateCsaTree(andWires, registers)
    return andWires + csaWires, csaInstances, andAssignments + csaAssignments


def printWires(file, wires):
    # Emit the Verilog wire/reg declarations. The wire list carries many
    # duplicates (wires survive several tree levels), so dedupe by name.
    printedWires = []
    for wire in wires:
        assert isinstance(wire, Wire)
        if wire in printedWires:
            continue
        file.write(wire.declaration())
        printedWires.append(wire)

def printInstances(file, instances):
    # Emit one instance per compressor, named U_<type>_<sequential index>.
    index = 0
    for instance in instances:
        assert isinstance(instance, Instance)
        connectionString = ", ".join([".%s(%s)" % (port, w) for port, w in instance.connectedWires.items()])
        file.write("%s U_%s_%d (%s);\n" % (instance.typename, instance.typename, index, connectionString))
        index += 1

def printAssignments(file, assignments):
    # Two passes: all continuous assigns first (AND matrix + vec rows),
    # then a single always block with every register (reg) update.
    for assignment in assignments:
        assert isinstance(assignment, Assign)
        if not assignment.dest.isReg:
            file.write(assignment.code())

    regAssignments = [ assignment for assignment in assignments if assignment.dest.isReg ]
    if len(regAssignments):
        # No reset: the registered wires are simply clocked (the consumer's
        # pipeline flushes them with real data on the first enabled cycle).
        file.write("\nalways @(posedge clk)\nbegin\n")
        for assignment in regAssignments:
            file.write("    ")
            file.write(assignment.code())
        file.write("end\n")

if __name__ == "__main__":
    import sys
    import argparse
    parser = argparse.ArgumentParser(description = "Multiplier tree generator")
    parser.add_argument('-a', dest = 'width_a', type = int, required = True)
    parser.add_argument('-b', dest = 'width_b', type = int, required = True)
    parser.add_argument('-o', dest = 'outfile', required = False)
    parser.add_argument('-r', dest = 'registers', type = int, default = 0,
                        help = "number of register levels. -r 1 is a special mode: "
                               "one mid-tree register (the -r 2 placement) and an "
                               "unregistered output vector. -r 0 or -r >= 2 are "
                               "unchanged classic layouts.")
    args = parser.parse_args()

    w, i, a = generateMultiplier("a", args.width_a, "b", args.width_b, args.registers)

    if args.outfile:
        outfile = open(args.outfile, 'w')
    else:
        outfile = sys.stdout

    width_out = args.width_a + args.width_b

    # The output file is self-contained: header, the two compressor cells
    # (adder_2 = half adder, adder_3 = full adder), then the mult module
    # whose body is the declarations + instances + assignments above,
    # closed by the final `assign out = vec_0 + vec_1;`.
    outfile.write(f'''// SPDX-License-Identifier: MIT
// This file was generated by: multiplier_gen.py -a {args.width_a} -b {args.width_b} -r {args.registers}

`timescale 1ns/100ps

module adder_2 (
    input wire a,
    input wire b,
    output wire l,
    output wire h
);
    assign h = a & b;
    assign l = a ^ b;
endmodule

module adder_3 (
    input wire a,
    input wire b,
    input wire c,
    output wire l,
    output wire h
);
    wire t = a ^ b;
    assign h = a & b ^ (c & t);
    assign l = t ^ c;
endmodule

module mult_{args.width_a}x{args.width_b} (
    input wire clk,
    input wire [{args.width_a-1}:0] a,
    input wire [{args.width_b-1}:0] b,
    output wire [{width_out-1}:0] out
);
''')

    printWires(outfile, w)
    printInstances(outfile, i)
    printAssignments(outfile, a)

    outfile.write('''
assign out = vec_0 + vec_1;
endmodule
''')