import argparse


class NumericListParser(argparse.ArgumentParser):
    def _parse_optional(self, arg_string):
        # argparse 默认把 -10,20 识别为选项，而不是列表参数的值。
        if arg_string.startswith("-") and "," in arg_string:
            fields = arg_string.replace(",", " ").split()
            try:
                for field in fields:
                    float(field)
            except ValueError:
                pass
            else:
                return None
        return super()._parse_optional(arg_string)
