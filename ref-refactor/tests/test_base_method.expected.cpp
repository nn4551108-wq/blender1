struct Geometry {
  int count = 0;
  bool need_attribute(int std) const
  {
    return std == count;
  }
};

struct Hair : Geometry {
  int curves = 0;
};

/* Method of a base class, the pointer is converted to the base first. */
int sync_hair(const Hair &hair)
{
  int total = hair.curves;
  if (hair.need_attribute(1)) {
    total += hair.count;
  }
  return total;
}

void caller()
{
  Hair hair;
  sync_hair(hair);
}
