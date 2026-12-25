import sys
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
from PIL import Image
from transformers import AutoProcessor
from lingbot_navi.navigation_transformer.prompts import *
from lingbot_navi.navigation_transformer.feedback import format_feedback, FeedbackPolicy
import torch
p = AutoProcessor.from_pretrained(sys.argv[1], local_files_only=True); tok = p.tokenizer
def n(messages, im=None):
    t = p.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, enable_thinking=False)
    i = p(text=[t], images=[im] if im is not None else None, return_tensors='pt', padding=False)
    ids = i['input_ids'][0]; return len(ids), int((ids == 248056).sum()), t
im = Image.new('RGB', (640, 480)); loc = 'The image pose is <|3d_pose|> at (+1.82,-3.73,-0.46), quaternion_xyzw=(-0.0012,+0.0019,+0.7644,+0.6447).'
pose = [1.8246, -3.7320, -.4577, -.0012, .0019, .7644, .6447]
rows = [('localization', n(make_messages('x', image=im, task='localization'), im)),
        ('grounding', n(make_messages('the round dining table', task='grounding'))),
        ('coordinate', n(make_messages('x', image=im, task='coordinate', goal_xyz=[-1.366958, 4.164281, -.513988], current_pose=pose, localization_answer=loc), im)),
        ('frontier', n(make_messages('the round dining table', task='grounding') + frontier_messages([1.82, -3.73, -.46]))),
        ('qa', n(make_messages('How many chairs are in the room?')))]
for k, (l, im_, t) in rows: print(f'{k}: total {l} tokens, image {im_}'); 
print('--- coordinate prompt text ---'); print(rows[2][1][2].replace('<|image_pad|>', '<IMG>'))
print('--- frontier prompt text ---'); print(rows[3][1][2])
for s in (640, 480), (640, 352), (1280, 720), (1920, 1080), (424, 240):
    print('image', s, 'tokens', n(make_messages('x', image=Image.new('RGB', s), task='localization'), Image.new('RGB', s))[1])
fb = format_feedback('center', torch.tensor([-2.25, -6.96, -.70]), FeedbackPolicy()); print('center feedback', repr(fb), len(tok.encode(fb, add_special_tokens=False)), tok.convert_ids_to_tokens(tok.encode(fb, add_special_tokens=False)))
fb = format_feedback('pose', torch.tensor(pose), FeedbackPolicy()); print('pose feedback', repr(fb), len(tok.encode(fb, add_special_tokens=False)))
for s in ('The image pose is <|3d_pose|>', '.<|im_end|>', 'The route is <|3d_trajectory|>', 'Answer: <|3d_center|>', '<|3d_viewpoint|>.<|im_end|>', '<|3d_viewpoint|>, <|3d_center|>', ABSENT + '<|im_end|>', IMAGE_ABSENT + '<|im_end|>'):
    e = tok.encode(s, add_special_tokens=False); print(len(e), tok.convert_ids_to_tokens(e))
