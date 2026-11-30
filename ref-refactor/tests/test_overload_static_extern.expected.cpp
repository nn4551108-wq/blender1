/* A static overload and an external function with the same name in one file. */
struct Element {
  int depth;
};

static int row_length(int width, const Element &element)
{
  return width * element.depth;
}

int row_length(int width, const Element *element)
{
  return row_length(width, *element);
}

int test(const Element &element)
{
  return row_length(4, &element) + row_length(4, element);
}
