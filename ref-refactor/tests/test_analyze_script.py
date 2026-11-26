
import unittest
import os
import sys
import tempfile

# Add the parent directory to sys.path to import analyze
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import analyze

class TestAnalyzeScript(unittest.TestCase):
    def test_multiline_invoke(self):
        diff_content = """diff --git a/source/blender/windowmanager/WM_types.hh b/source/blender/windowmanager/WM_types.hh
index b4c09c451d9..33e27ab4a01 100644
--- a/source/blender/windowmanager/WM_types.hh
+++ b/source/blender/windowmanager/WM_types.hh
@@ -1082,8 +1082,8 @@ struct wmOperatorType {
    * canceled due to some external reason, cancel is called
    * See defines below for return values.
    */
-  wmOperatorStatus (*invoke)(bContext *C,
-                             wmOperator *op,
+  wmOperatorStatus (*invoke)(bContext &C,
+                             wmOperator &op,
                              const wmEvent *event) ATTR_WARN_UNUSED_RESULT = nullptr;
 
   /**
"""
        with tempfile.NamedTemporaryFile(mode='w', delete=False) as tmp:
            tmp.write(diff_content)
            tmp_path = tmp.name

        try:
            results = analyze.parse_diff(tmp_path)
            
            # We expect wmOperatorType::invoke to be present
            self.assertIn("wmOperatorType::invoke", results)
            
            # Check for indices 0 and 1
            indices = results["wmOperatorType::invoke"]
            self.assertIn("0", indices, "Should detect change in 1st argument (bContext)")
            self.assertIn("1", indices, "Should detect change in 2nd argument (wmOperator)")
            
        finally:
            if os.path.exists(tmp_path):
                os.remove(tmp_path)

if __name__ == '__main__':
    unittest.main()
