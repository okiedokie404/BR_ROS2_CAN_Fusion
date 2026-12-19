# Test files for can_fusion_odom package

import pytest


def test_copyright():
    """Placeholder copyright test"""
    assert True


def test_package_imports():
    """Test that package can be imported"""
    try:
        import can_fusion_odom
        assert True
    except ImportError:
        pytest.fail("Failed to import can_fusion_odom")
