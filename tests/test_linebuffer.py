"""The C++ LineBuffer, built with the system compiler since the SWIG extension
is only built when pypilot is installed."""
import os
import shutil
import subprocess
import warnings

import pytest

SOURCE = os.path.join(os.path.dirname(__file__), '..', 'pypilot', 'linebuffer')

# reads lines from stdin with LineBuffer and prints the length of each
DRIVER = r'''
#include <stdio.h>
#include <string.h>
#include <poll.h>
#include "linebuffer.h"

int main()
{
    LineBuffer b(0);
    for(;;) {
        const char *line;
        while((line = b.line()))
            printf("%d\n", (int)strlen(line));
        struct pollfd p = {0, POLLIN, 0};
        poll(&p, 1, -1);
        if(!b.recv())
            return 0;
    }
}
'''


# a driver that never exits (as an AddressSanitizer runtime that can't start
# does, repeating DEADLYSIGNAL) fails its test instead of the whole run
TIMEOUT = 60


def build(compiler, d, flags):
    exe = d / ('driver' + ''.join(flags).replace('-', '_').replace('=', '_'))
    subprocess.run([compiler, '-O1', *flags, '-I', SOURCE, str(d / 'driver.cpp'),
                    os.path.join(SOURCE, 'linebuffer.cpp'), '-o', str(exe)], check=True)
    return str(exe)


def runs(exe):
    try:
        result = subprocess.run([exe], input=b'a=1\n', capture_output=True, timeout=10)
    except subprocess.TimeoutExpired:
        return False
    return result.returncode == 0 and result.stdout == b'4\n'


@pytest.fixture(scope='module')
def driver(tmp_path_factory):
    compiler = shutil.which('g++') or shutil.which('c++')
    if not compiler:
        pytest.skip('no C++ compiler')
    d = tmp_path_factory.mktemp('linebuffer')
    (d / 'driver.cpp').write_text(DRIVER)
    # AddressSanitizer catches out of bounds access, but some compilers' ASan
    # runtime can't start on some kernels (older GCCs with more address bits
    # randomised). Then test the plain build rather than nothing.
    # It fails at random when it fails, so try it a few times.
    exe = build(compiler, d, ['-fsanitize=address'])
    if not all(runs(exe) for i in range(20)):
        warnings.warn('AddressSanitizer build of the LineBuffer driver does not run here; '
                      'testing it without ASan')
        exe = build(compiler, d, [])
    return exe


def line_lengths(driver, data):
    out = subprocess.run([driver], input=data, capture_output=True, check=True,
                         timeout=TIMEOUT).stdout.decode()
    return [int(n) for n in out.splitlines() if n.isdigit()], out


def test_short_lines(driver):
    lengths, _ = line_lengths(driver, b'a=1\nbb=2\n')
    assert lengths == [4, 5]  # with their newlines


@pytest.mark.parametrize('size', [16382, 16383, 16384, 16385, 40000, 200000, (1 << 20) - 1])
def test_long_lines(driver, size):
    # pypilot's list of values is one line, and can pass 16 KB
    long_line = b'v' * (size - 1) + b'\n'
    lengths, _ = line_lengths(driver, b'x=1\n' + long_line + b'y=2\n')
    assert lengths == [4, size, 4]


@pytest.mark.parametrize('size', [(1 << 20) - 1, 1 << 20, (1 << 20) + 123, (3 << 20) + 123])
def test_runaway_input_is_dropped(driver, size):
    # input with no newline doesn't grow the buffer without limit
    lengths, out = line_lengths(driver, b'first=1\n' + b'z' * size + b'\nok=1\nlast=2\n')
    assert 'overflow' in out
    assert lengths == [8, 5, 7]  # no suffix of the oversized line may be returned
