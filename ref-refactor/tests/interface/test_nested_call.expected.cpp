
struct bContext;
struct ReportList;

ReportList *CTX_wm_reports(bContext &C);
void BKE_report(ReportList *reports, int type, const char *msg);

void test_nested(bContext *C) {
  BKE_report(CTX_wm_reports(*C), 1, "test");
}
