#include <vector>

/* vector<bool>::operator[] const returns bool instead of a proxy reference. */
void mark(std::vector<bool> &visited, int i)
{
  visited[i] = true;
}

bool is_marked(std::vector<bool> &visited, int i)
{
  return visited[i];
}

/* Const overloads of operator[], begin() and size() are used for reading. */
int sum(const std::vector<int> &values)
{
  int total = 0;
  for (const int value : values) {
    total += value;
  }
  return total + values[0] + int(values.size());
}

void assign(std::vector<int> &values)
{
  values[0] = 1;
}

void increment(std::vector<int> &values)
{
  for (int &value : values) {
    value++;
  }
}
