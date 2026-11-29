struct Vertex {
  float x;
};

static float sum(const int count, const Vertex vertices[4])
{
  float result = 0.0f;
  for (int i = 0; i < count; i++) {
    result += vertices[i].x;
  }
  return result;
}

int main()
{
  Vertex vertices[4] = {};
  return int(sum(4, vertices));
}
