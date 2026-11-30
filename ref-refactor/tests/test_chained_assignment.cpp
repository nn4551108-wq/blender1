/* The result of assigning a pointer can be used again. */
struct Item {
  Item *next;
  int value;
};

int test(Item *first)
{
  Item *iter;
  Item *start;
  iter = start = first;
  iter->value = 1;
  int count = 0;
  do {
    count += iter->value;
  } while ((iter = iter->next) != start);
  return count;
}
