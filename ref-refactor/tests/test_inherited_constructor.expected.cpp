/* Calls to inherited constructors are calls to the base class constructor. */
struct Node {
  int value;
};

class Parser {
 public:
  Parser(const Node *node, int *counter) : node_(*node), counter_(*counter) {}
  virtual ~Parser() = default;
  virtual int compute() = 0;

 protected:
  const Node &node_;
  int &counter_;
};

/* Constructor call in a macro body, its arguments can't be edited. */
#define PARSER_BEGIN \
  class DerivedParser : public Parser { \
   public: \
    using Parser::Parser; \
    int compute() override; \
  }; \
  static int parse(const Node *node, int *counter) \
  { \
    return DerivedParser(node, counter).compute(); \
  } \
  int DerivedParser::compute() \
  {

#define PARSER_END }

PARSER_BEGIN
return node_.value + counter_;
PARSER_END

class OtherParser : public Parser {
 public:
  using Parser::Parser;
  int compute() override
  {
    return node_.value;
  }
};

int test(const Node &node, int &counter)
{
  return parse(&node, &counter) + OtherParser(&node, &counter).compute();
}
