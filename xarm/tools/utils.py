#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2020, UFACTORY, Inc.
# All rights reserved.
#
# Author: Vinman <vinman.wen@ufactory.cc> <vinman.cub@gmail.com>
import time
import sys
import traceback


def pprint(*args, **kwargs):
    try:
        stack_tuple = traceback.extract_stack()[0]
        # filename = stack_tuple[0]
        linenumber = stack_tuple[1]
        # funcname = stack_tuple[2]
        print('[{}][line:{}]'.format(
            time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(time.time())),
            linenumber
        ), end=' ')
    except:
        pass
    print(*args, **kwargs)


def is_prime(n):
    if n == 2 or n == 3:
        return True
    if n <= 1 or n % 2 == 0 or n % 3 == 0:
        return False
    i = 5
    while i * i <= n:
        if n % i == 0 or n % (i + 2) == 0:
            return False
        i += 6
    return True

