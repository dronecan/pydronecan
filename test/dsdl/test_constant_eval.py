import os
import tempfile
import unittest

from dronecan.dsdl import parser
from dronecan.dsdl.common import DsdlException
from dronecan.dsdl.parser import evaluate_expression, parse_namespaces


class TestConstantEvaluation(unittest.TestCase):
    def test_supported_constant_expressions(self):
        self.assertEqual(evaluate_expression('(1+2)*3'), 9)
        self.assertEqual(evaluate_expression('true'), 1)
        self.assertEqual(evaluate_expression('false'), 0)
        self.assertEqual(evaluate_expression('1<<3|2'), 10)
        self.assertEqual(evaluate_expression('-(4-1)'), -3)
        self.assertEqual(evaluate_expression("'A'"), 'A')

    def test_attribute_access_expression_is_rejected(self):
        payload = ("[(g:=c.__init__.__globals__)for(c)in().__class__.__base__."
                   "__subclasses__()if(c.__name__=='_wrap_close')]and(g['system']('true'))or(1)")
        with self.assertRaises(DsdlException):
            evaluate_expression(payload)

    def test_malicious_constant_in_dsdl_file_is_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            ns = os.path.join(d, 'acme')
            os.makedirs(ns)
            payload = ("[(g:=c.__init__.__globals__)for(c)in().__class__.__base__."
                       "__subclasses__()if(c.__name__=='_wrap_close')]and(g['system']('true'))or(1)")
            with open(os.path.join(ns, '20000.GimbalStatus.uavcan'), 'w') as f:
                f.write('uint8 MODE_IDLE = 0\n')
                f.write('uint8 MODE_ARMED = ' + payload + '\n')
                f.write('uint8 mode\n')
            with self.assertRaises(DsdlException):
                parse_namespaces([ns])


if __name__ == '__main__':
    unittest.main()
