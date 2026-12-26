from ament_flake8.main import main_with_errors
from ament_pep257.main import main as pep257
import pytest


@pytest.mark.linter
def test_flake8():
    rc, errors = main_with_errors(argv=[])
    assert rc == 0, '\n'.join(errors)


@pytest.mark.linter
def test_pep257():
    assert pep257(argv=['.', 'test']) == 0
