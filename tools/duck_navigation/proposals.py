"""Image-only colour-region proposals; the VLM chooses semantics, never coordinates.

No scene IDs, known door colours or simulator poses. This lightweight prototype
requires a door panel distinguishable from its surrounding wall; it is not a
general instance segmentation model.
"""
from collections import deque
import io
import numpy as np
from PIL import Image,ImageDraw,ImageFilter


def candidates(image):
    hsv=np.asarray(image.convert('RGB').resize((160,120)).convert('HSV'))
    labels=(hsv[:,:,0].astype(int)//43)
    labels[hsv[:,:,1]<38]=6
    labels[hsv[:,:,2]<32]=7
    boxes=[]
    for label in range(8):
        mask=Image.fromarray((labels==label).astype('uint8')*255)
        mask=mask.filter(ImageFilter.MaxFilter(3)).filter(ImageFilter.MinFilter(3))
        mask=np.asarray(mask)>0
        seen=np.zeros(mask.shape,dtype=bool)
        for row,col in zip(*np.where(mask)):
            if seen[row,col]:continue
            seen[row,col]=True;queue=deque([(row,col)]);pixels=[]
            while queue:
                r,c=queue.popleft();pixels.append((r,c))
                for nr,nc in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if 0<=nr<120 and 0<=nc<160 and mask[nr,nc] and not seen[nr,nc]:
                        seen[nr,nc]=True;queue.append((nr,nc))
            if len(pixels)<192:continue
            rr,cc=zip(*pixels);x0,x1=min(cc),max(cc)+1;y0,y1=min(rr),max(rr)+1
            if y1-y0<24 or x1-x0<5 or len(pixels)/((y1-y0)*(x1-x0))<.45:continue
            boxes.append({'box':[float(x0/160),float(y0/120),float(x1/160),float(y1/120)],'pixels':len(pixels),
                          'fill':float(len(pixels)/((y1-y0)*(x1-x0)))})
    boxes=sorted(boxes,key=lambda b:b['pixels'],reverse=True)[:10]
    return [dict(b,id=i) for i,b in enumerate(boxes)]


def proposal_image(image, proposals):
    marked=image.convert('RGB').copy();draw=ImageDraw.Draw(marked)
    w,h=marked.size
    for proposal in proposals:
        b=proposal['box'];coords=(b[0]*w,b[1]*h,b[2]*w-1,b[3]*h-1)
        draw.rectangle(coords,outline='#ff32e0',width=2)
        x=max(0,int(coords[0])+3);y=max(0,int(coords[1])+3)
        draw.rectangle((x,y,x+55,y+21),fill='black')
        draw.text((x+4,y+5),'ID '+str(proposal['id']),fill='white')
    buf=io.BytesIO();marked.save(buf,format='JPEG',quality=90)
    return buf.getvalue()


def selected_target(raw, proposals):
    if type(raw.get('found')) is not bool:raise ValueError('Invalid found field')
    if not raw['found']:
        return {**raw,'box':[0,0,1,1],'confidence':0,'candidate_id':-1,'grounding':'image_region_selection'}
    identifier=raw.get('candidate_id')
    if type(identifier) is not int or not 0<=identifier<len(proposals):
        raise ValueError('VLM did not select an image-grounded candidate')
    return {**raw,'model_box':raw.get('box'),'box':proposals[identifier]['box'],
            'grounding':'image_region_selection','candidate_count':len(proposals)}
