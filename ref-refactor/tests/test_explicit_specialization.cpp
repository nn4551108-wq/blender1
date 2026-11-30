/* Primary templates keep the signature their explicit specializations match. */
struct Settings {
  bool is_sequence;
};

template<typename Schema> static bool has_animations(Schema &schema, Settings *settings)
{
  return schema.animated || settings->is_sequence;
}

struct CurvesSchema {
  bool constant;
};

template<> bool has_animations(CurvesSchema &schema, Settings *settings)
{
  settings->is_sequence = true;
  return !schema.constant;
}

struct MeshSchema {
  bool animated;
};

bool test(MeshSchema &mesh, CurvesSchema &curves, Settings &settings)
{
  return has_animations(mesh, &settings) || has_animations(curves, &settings);
}
