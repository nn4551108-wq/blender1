struct bContext {};

struct WorkspaceStatus {
  WorkspaceStatus(const bContext &C)
  {
    bContext other = C;
  }
};

void test_func(const bContext &C)
{
  bContext other = C;
  WorkspaceStatus status(C);
}
