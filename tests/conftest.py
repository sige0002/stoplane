import pytest
from stoplane import Model


@pytest.fixture
def rail():
    def build(*, bar=0.8, error=0, speed=1.5, acceleration=4):
        return Model(
            dict(
                joints=[
                    dict(
                        name="x",
                        type="prismatic",
                        axis=[1, 0, 0],
                        lower=-2,
                        upper=2,
                        speed=speed,
                        acceleration=acceleration,
                        error=error,
                    )
                ],
                capsules=[
                    dict(name="car", joint="x", a=[0, 0, 0], b=[0, 0, 0], radius=0.1),
                    dict(name="post", a=[bar, 0, 0], b=[bar, 0, 0], radius=0.1),
                ],
            )
        )

    return build
