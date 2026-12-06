//-----------------------------------------------------------------------------
// cordic_pkg : elaboration-time constant helpers shared by all CORDIC modules
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
package cordic_pkg;
 
  localparam real PI = 3.14159265358979323846;
 
  // real -> signed fixed point with FRAC fractional bits (round to nearest)
  function automatic longint fix (real r, int frac);
    return longint'(r * (2.0 ** real'(frac)));
  endfunction
 
  // sqrt for 1 <= v <= 2 by Newton iteration (plain arithmetic: $sqrt/$atan are not accepted in constant
  // functions by Questa, vlog-14437)
  function automatic real sqrt_c (real v);
    real s;
    s = v;
    for (int i = 0; i < 40; i++)
      s = 0.5 * (s + v / s);
    return s;
  endfunction
 
  // atan(2^-i) in radians: PI/4 for i = 0, Taylor series x - x^3/3 + x^5/5 ... (x <= 0.5) otherwise
  function automatic real atan_rad (int i);
    real x, x2, term, sum;
    if (i == 0)
      return PI / 4.0;
    x    = 2.0 ** (-1.0 * real'(i));
    x2   = x * x;
    term = x;
    sum  = 0.0;
    for (int k = 0; k < 60; k++)
      begin
        sum  = sum + ((k % 2 == 0) ? term : -term) / real'(2 * k + 1);
        term = term * x2;
      end
    return sum;
  endfunction
 
  // 1/K after `iters` micro-rotations, K = prod(sqrt(1 + 2^-2i))
  function automatic real inv_gain (int iters);
    real k;
    k = 1.0;
    for (int i = 0; i < iters; i++)
      k = k * sqrt_c(1.0 + 2.0 ** (-2.0 * real'(i)));
    return 1.0 / k;
  endfunction
 
endpackage

