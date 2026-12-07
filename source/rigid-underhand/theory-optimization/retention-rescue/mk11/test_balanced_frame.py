from pathlib import Path
import runpy,unittest
P=Path(__file__).resolve().parent
class Balanced(unittest.TestCase):
 def test_relocated_ties_and_continuous_side_columns(self):
  src=P/'balanced_frame.py';self.assertTrue(src.exists(),'Missing balanced load-path geometry')
  m=runpy.run_path(str(src));s=m['end_frame']();old=m['c']['end_frame']();box=m['c']['box']
  self.assertTrue(s.isValid());self.assertEqual(len(s.Solids()),1)
  self.assertEqual(m['RODS'],[(-46.,16.),(0.,48.),(46.,16.)])
  for x in [-40.3,40.3]:
   column=box(x-.7,x+.7,-13,-3,-4,30)
   self.assertLess(column.cut(s).Volume(),1e-5)
  self.assertLess(s.Volume(),old.Volume()*1.05,'No major material increase for this comparison')
if __name__=='__main__':unittest.main()
