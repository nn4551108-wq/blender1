struct ID {};
struct Scene { ID id; };
struct bContext {};
struct ToolSettings {};

Scene *CTX_data_scene(bContext &C);
ToolSettings *CTX_data_tool_settings(bContext &C);

void RNA_pointer_create_id_subdata(ID &id, void *type, void *data);

void test_complex(void *data) {
  bContext *C = (bContext *)data;
  // mimics: *reinterpret_cast<ID *>(CTX_data_scene(C))
  RNA_pointer_create_id_subdata(
      *reinterpret_cast<ID *>(CTX_data_scene(*C)), nullptr, CTX_data_tool_settings(*C));
}