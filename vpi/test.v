// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

module main;

reg[31:0] a;
reg[31:0] b;
reg[31:0] c;
integer errors;

task verify;
input[31:0] expected;
begin
	$display("a = %x, b = %x, c = %x", a, b, c);
	
	if(c === expected)
		$display("Test PASSED");
	else begin
		$display("Test FAILED");
		errors = errors + 1;
	end
end
endtask

initial begin
	errors = 0;
	
	$display("\nTesting fmul...\n");
	
	a = 32'h3f800000;
	b = 32'hBf800000;
	c = $fmul(a, b);
	verify(32'hbf800000); // 1.0 * -1.0 = -1.0
	
	a = 32'h3f800000;
	b = 32'hXXXXXXXX;
	c = $fmul(a, b);
	verify(32'hxxxxxxxx); // 1.0 * x = x
	
	a = 32'hXXXXXXXX;
	b= 32'h3f800000;
	c = $fmul(a, b);
	verify(32'hxxxxxxxx); // x * 1.0 = x
	
	a = 32'h00000000;
	b= 32'h7f800000;
	c = $fmul(a, b);
	verify(32'hffc00000); // 0.0 * +Inf = QNaN
		
	$display("\nTesting fadd...\n");
	
	a = 32'h3f800000;
	b = 32'h3f800000;
	c = $fadd(a, b);
	verify(32'h40000000); // 1.0 + 1.0 = 2.0
		
	a = 32'h3f800000;
	b = 32'hbf800000;
	c = $fadd(a, b);
	verify(32'h00000000); // 1.0 - 1.0 = 0.0

	a = 32'h3f800000;
	b = 32'hXXXXXXXX;
	c = $fadd(a, b);
	verify(32'hxxxxxxxx); // 1.0 + x = x
	
	a = 32'hXXXXXXXX;
	b= 32'h3f800000;
	c = $fadd(a, b);
	verify(32'hxxxxxxxx); // x + 1.0 = x

	$display("\nTesting fsub...\n");
	
	a = 32'h3f800000;
	b = 32'h3f800000;
	c = $fsub(a, b);
	verify(32'h00000000); // 1.0 + 1.0 = 2.0
		
	a = 32'h3f800000;
	b = 32'hbf800000;
	c = $fsub(a, b);
	verify(32'h40000000); // 1.0 - 1.0 = 0.0

	a = 32'h3f800000;
	b = 32'hXXXXXXXX;
	c = $fsub(a, b);
	verify(32'hxxxxxxxx); // 1.0 + x = x
	
	a = 32'hXXXXXXXX;
	b= 32'h3f800000;
	c = $fsub(a, b);
	verify(32'hxxxxxxxx); // x + 1.0 = x

	$display("\nTesting fmin...\n");

	a = 32'h3f800000;
	b = 32'hbf800000;
	c = $fmin(a, b);
	verify(32'hbf800000); // min(+1, -1) = -1

	a = 32'hbf800000;
	b = 32'h3f800000;
	c = $fmin(a, b);
	verify(32'hbf800000); // min(-1, +1) = -1

	a = 32'h00000000;
	b = 32'h80000000;
	c = $fmin(a, b);
	verify(32'h80000000); // min(+0, -0) = -0  (IEEE Std 5.3.1, not operand 2)

	a = 32'h80000000;
	b = 32'h00000000;
	c = $fmin(a, b);
	verify(32'h80000000); // min(-0, +0) = -0

	a = 32'h3f800000;
	b = 32'h7fc00000;
	c = $fmin(a, b);
	verify(32'h3f800000); // min(+1, qNaN) = +1

	a = 32'h7fc00000;
	b = 32'h3f800000;
	c = $fmin(a, b);
	verify(32'h3f800000); // min(qNaN, +1) = +1

	a = 32'h7fc00000;
	b = 32'hffc00000;
	c = $fmin(a, b);
	verify(32'h7fc00000); // min(qNaN, qNaN) = operand 1

	$display("\nTesting fmax...\n");

	a = 32'h3f800000;
	b = 32'hbf800000;
	c = $fmax(a, b);
	verify(32'h3f800000); // max(+1, -1) = +1

	a = 32'hbf800000;
	b = 32'h3f800000;
	c = $fmax(a, b);
	verify(32'h3f800000); // max(-1, +1) = +1

	a = 32'h00000000;
	b = 32'h80000000;
	c = $fmax(a, b);
	verify(32'h00000000); // max(+0, -0) = +0  (IEEE Std 5.3.1, not operand 2)

	a = 32'h80000000;
	b = 32'h00000000;
	c = $fmax(a, b);
	verify(32'h00000000); // max(-0, +0) = +0

	a = 32'h3f800000;
	b = 32'h7fc00000;
	c = $fmax(a, b);
	verify(32'h3f800000); // max(+1, qNaN) = +1

	a = 32'h7fc00000;
	b = 32'h3f800000;
	c = $fmax(a, b);
	verify(32'h3f800000); // max(qNaN, +1) = +1

	a = 32'h7fc00000;
	b = 32'hffc00000;
	c = $fmax(a, b);
	verify(32'h7fc00000); // max(qNaN, qNaN) = operand 1

	$display();
	if(errors == 0)
		$display("All tests PASSED");
	else
		$display("%0d tests FAILED", errors);
end
endmodule
