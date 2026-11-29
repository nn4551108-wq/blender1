#define NUM_VALUES 4

struct Data {
  float values[NUM_VALUES];
};

/* All callers pass arrays of the same size. */
static float sum(const float (&values)[NUM_VALUES])
{
  return values[0] + values[1] + values[2] + values[3];
}

/* Passed on to a fixed size parameter. */
static float sum_wrapper(const float (&values)[NUM_VALUES])
{
  return sum(values);
}

/* Arrays of different sizes. */
static float get(const float values[], const int i)
{
  return values[i];
}

/* Potentially null. */
static float get_or_zero(const float *values, const int i)
{
  return values ? values[i] : 0.0f;
}

/* Modified. */
static float walk(const float *values, const int n)
{
  float result = 0.0f;
  for (int i = 0; i < n; i++) {
    result += values[0];
    values++;
  }
  return result;
}

int main()
{
  float a[NUM_VALUES] = {};
  float b[8] = {};
  Data data = {};
  float result = sum(a) + sum(data.values) + sum_wrapper(a);
  result += get(a, 1) + get(b, 7);
  result += get_or_zero(nullptr, 0) + get_or_zero(b, 1);
  result += walk(b, 8);
  return int(result);
}
