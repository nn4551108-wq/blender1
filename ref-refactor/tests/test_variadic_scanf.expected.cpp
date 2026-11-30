/* Pointers passed to scanf are written, to printf are read. */
#include <cstdio>

struct UUID {
  unsigned int time_low;
  char name[8];
};

bool parse(UUID &uuid, const char *buffer)
{
  return std::sscanf(buffer, "%8x", &uuid.time_low) == 1;
}

void print(const UUID &uuid)
{
  std::printf("%s %u\n", uuid.name, uuid.time_low);
}

void test(UUID &uuid)
{
  parse(uuid, "0");
  print(uuid);
}
