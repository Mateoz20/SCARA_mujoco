# Makes the images, the GIFs and the plots of the media folder.
from pathlib import Path

import mujoco
from PIL import Image

from scara.plots import plot_contact, plot_motion, plot_torques, plot_workspace
from scara.simulation import load_model, set_position, simulate

MEDIA = Path(__file__).parent/"media"
FPS = 15


def take_picture(renderer, model, data):
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    renderer.update_scene(data, camera)
    return Image.fromarray(renderer.render())


def render(res, name):
    model, data = load_model(res["task"], res["payload"])

    # one big image at 7.5 s
    renderer = mujoco.Renderer(model, 1080, 1920)
    set_position(model, data, res, 7500)
    take_picture(renderer, model, data).save(MEDIA/f"{name}.png")
    renderer.close()

    # animation
    renderer = mujoco.Renderer(model, 360, 640)
    frames = []
    for k in range(0, len(res["t"]), round(1000/FPS)):
        set_position(model, data, res, k)
        frames.append(take_picture(renderer, model, data))
    renderer.close()
    for i in range(FPS):        # stop for 1 s at the end
        frames.append(frames[-1])

    # same colours for all the frames, otherwise the background flickers
    palette = frames[len(frames)//2].quantize(255, method=Image.Quantize.MAXCOVERAGE)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(MEDIA/f"{name}.gif", save_all=True, append_images=frames[1:],
                   duration=round(1000/FPS), loop=0, optimize=True)


abc = simulate("ABC", payload=0.5)
abc_1kg = simulate("ABC", payload=1.0)
ade = simulate("ADE")

render(abc, "abc")
render(ade, "ade")
plot_motion(abc).savefig(MEDIA/"abc_motion.png", dpi=130)
plot_torques([abc, abc_1kg]).savefig(MEDIA/"abc_torques.png", dpi=130)
plot_contact(abc).savefig(MEDIA/"abc_contact.png", dpi=130)
plot_motion(ade).savefig(MEDIA/"ade_motion.png", dpi=130)
plot_torques([ade]).savefig(MEDIA/"ade_torques.png", dpi=130)
plot_workspace().savefig(MEDIA/"workspace.png", dpi=130)
