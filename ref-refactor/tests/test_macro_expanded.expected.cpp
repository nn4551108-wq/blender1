struct NodeType {
  static NodeType *add(const char *, const void *) { return nullptr; }
  void register_input(int) const {}
};

/* Simulates NODE_DEFINE macro: expands to function definitions
 * using the macro argument as a class name. The tool should NOT
 * try to refactor functions defined inside this macro. */
#define NODE_DEFINE(structname) \
  const NodeType *structname::node_type_ = nullptr; \
  const NodeType *structname::get_node_type() \
  { \
    return node_type_; \
  } \
  template<typename T> const NodeType *structname::register_type()

struct MyNode {
  static const NodeType *get_node_type();
  template<typename T> static const NodeType *register_type();
  static const NodeType *node_type_;
};

NODE_DEFINE(MyNode)
{
  const NodeType &type = *NodeType::add("mynode", nullptr);
  type.register_input(42);
  return &type;
}

/* Regular function that should still be converted. */
void use_node(const NodeType &t)
{
  t.register_input(1);
}

void caller()
{
  NodeType t;
  use_node(t);
}
