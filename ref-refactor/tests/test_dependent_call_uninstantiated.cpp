/* Dependent calls in templates that are never instantiated. */
template<typename Real> int solve(Real a, Real b, Real *x0, Real *x1)
{
  *x0 = a;
  *x1 = b;
  return 2;
}

/* Not instantiated, the call is never resolved. */
template<typename Real> int solve(const Real *coeffs, Real *solutions)
{
  return solve(coeffs[0], coeffs[1], solutions + 0, solutions + 1);
}

int test(float *x)
{
  return solve(1.0f, 2.0f, x, x + 1);
}
