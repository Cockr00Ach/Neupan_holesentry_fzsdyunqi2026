import numpy as np
import pytest
import yaml
from PIL import Image

from global_planner import GlobalPlanner


@pytest.mark.parametrize('negate', [False, True])
def test_allow_unknown_keeps_confirmed_wall_and_source_map(tmp_path, negate):
    free, unknown, occupied = (0, 127, 255) if negate else (254, 205, 0)
    pixels = np.full((60, 80), free, dtype=np.uint8)
    pixels[:, 35:45] = unknown
    pixels[[0, -1], :] = occupied
    pixels[:, [0, -1]] = occupied
    path = tmp_path/'map.yaml'
    image = tmp_path/'map.pgm'
    Image.fromarray(pixels).save(image)
    path.write_text(yaml.safe_dump(dict(image=image.name,resolution=.1,
        origin=[0.,0.,0.],negate=int(negate),free_thresh=.196,occupied_thresh=.65)))
    conservative = GlobalPlanner(str(path), inflation_radius=.3)
    permissive = GlobalPlanner(str(path), inflation_radius=.3, unknown_is_obstacle=False)
    assert conservative.plan((2.,3.), (6.,3.)) is None
    route = permissive.plan((2.,3.), (6.,3.))
    assert route and permissive.is_free((4.,3.))
    np.testing.assert_array_equal(permissive.pixel, pixels)
    np.testing.assert_array_equal(np.asarray(Image.open(image)), pixels)
    # Changing that same corridor to an observed wall must still block passage.
    pixels[:,35:45] = occupied
    Image.fromarray(pixels).save(image)
    blocked = GlobalPlanner(str(path), inflation_radius=.3, unknown_is_obstacle=False)
    assert blocked.plan((2.,3.), (6.,3.)) is None
    assert not blocked.is_free((3.4,3.))
