"""RGB foreground outline guided by the nearest ToF group, computed on the PC.

The polygon is a 2D appearance estimate. It never creates additional 3D points.
"""
import cv2
import numpy as np


def rough_outline(image, points, groups, roi=None):
    height,width = image.shape[:2]
    if not roi and (not groups or len(points)<2):
        return {'available':False,'reason':'可靠測點不足'}
    group = min(groups,key=lambda g:g['median_mm']) if groups else {'median_mm':0,'bbox':[0,0,width-1,height-1]}
    seeds = [p for p in points if abs(p['tof_mm']-group['median_mm']) <= 120
             and group['bbox'][0]<=p['u']<=group['bbox'][2]
             and group['bbox'][1]<=p['v']<=group['bbox'][3]]
    if roi:
        x0,y0,x1,y1 = [int(v) for v in roi]
        seeds = [p for p in points if x0<=p['u']<=x1 and y0<=p['v']<=y1]
        selection = [x0,y0,x1,y1]
        x0,y0,x1,y1 = x0-12,y0-12,x1+12,y1+12
    else:
        x0,y0,x1,y1 = group['bbox']
        px=max(40,int((x1-x0)*.4));py=max(80,int((y1-y0)))
        x0,y0,x1,y1 = x0-px,y0-py,x1+px,y1+py
    x0,y0,x1,y1 = max(0,x0),max(0,y0),min(width-1,x1),min(height-1,y1)
    if (not roi and len(seeds)<2) or x1-x0<12 or y1-y0<12:
        return {'available':False,'reason':'請框選目標範圍後再找輪廓'}
    crop=image[y0:y1+1,x0:x1+1]
    scale=min(1.,224/max(crop.shape[:2]))
    small=cv2.resize(crop,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
    if float(np.std(cv2.cvtColor(small,cv2.COLOR_BGR2GRAY)))<3:
        return {'available':False,'reason':'RGB 對比不足，沒有明確外輪廓'}
    mask=np.full(small.shape[:2],cv2.GC_PR_BGD,np.uint8)
    seedxy=np.array([[round((p['u']-x0)*scale),round((p['v']-y0)*scale)] for p in seeds],np.int32)
    if not roi:
        hull=cv2.convexHull(seedxy.reshape(-1,1,2))
        cv2.fillConvexPoly(mask,hull,cv2.GC_PR_FGD)
        for x,y in seedxy:
            cv2.circle(mask,(int(x),int(y)),max(2,round(5*scale)),cv2.GC_FGD,-1)
    # Farther ToF samples anchor background; the crop perimeter is only probable
    # background near seeds, so objects may approach the search-window boundary.
    mask[:2,:]=mask[-2:,:]=mask[:,:2]=mask[:,-2:]=cv2.GC_BGD
    for p in points:
        if abs(p['tof_mm']-group['median_mm'])>180 and x0<=p['u']<=x1 and y0<=p['v']<=y1:
            cv2.circle(mask,(round((p['u']-x0)*scale),round((p['v']-y0)*scale)),2,cv2.GC_BGD,-1)
    try:
        if roi:
            a,b,c,d=selection
            rectangle=(max(1,round((a-x0)*scale)),max(1,round((b-y0)*scale)),
                       max(2,round((c-a)*scale)),max(2,round((d-b)*scale)))
            cv2.grabCut(small,mask,rectangle,np.zeros((1,65),np.float64),np.zeros((1,65),np.float64),3,cv2.GC_INIT_WITH_RECT)
        else:
            cv2.grabCut(small,mask,None,np.zeros((1,65),np.float64),np.zeros((1,65),np.float64),2,cv2.GC_INIT_WITH_MASK)
    except cv2.error:
        return {'available':False,'reason':'RGB 前景不足，請重新框選'}
    binary=np.uint8((mask==cv2.GC_FGD)|(mask==cv2.GC_PR_FGD))*255
    binary=cv2.morphologyEx(binary,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    candidates=[]
    for contour in contours:
        area=cv2.contourArea(contour)
        support=sum(cv2.pointPolygonTest(contour,(float(x),float(y)),False)>=0 for x,y in seedxy)
        if area>=100*scale*scale and area<.92*binary.size and (roi or support>=2):
            candidates.append((support,area,contour))
    if not candidates:
        return {'available':False,'reason':'外輪廓不明確，可用框選輔助'}
    _,_,contour=max(candidates,key=lambda value:(value[1],value[0]) if roi else (value[0],value[1]))
    polygon=cv2.approxPolyDP(contour,max(1.,.004*cv2.arcLength(contour,True)),True).reshape(-1,2)
    polygon=np.rint(polygon/scale+[x0,y0]).astype(np.int32)
    inside=[]
    for p in seeds:
        sx,sy=round((p['u']-x0)*scale),round((p['v']-y0)*scale)
        if (0<=sx<binary.shape[1] and 0<=sy<binary.shape[0] and binary[sy,sx]
            and cv2.pointPolygonTest(polygon.reshape(-1,1,2),(float(p['u']),float(p['v'])),False)>=0):
            inside.append(p)
    return {'available':True,'polygon':polygon.tolist(),'samples':len(inside),
            'nearest_mm':min(p['tof_mm'] for p in inside) if inside else None,
            'median_mm':float(np.median([p['tof_mm'] for p in inside])) if inside else None,
            'mode':'selected' if roi else 'automatic-nearest',
            'source':'RGB GrabCut guided by ToF; approximate 2D exterior only'}


def draw_outline(image, result):
    if not result.get('available'):
        return
    polygon=np.array(result['polygon'],np.int32).reshape(-1,1,2)
    tint=image.copy()
    cv2.fillPoly(tint,[polygon],(70,220,90))
    cv2.addWeighted(tint,.12,image,.88,0,dst=image)
    cv2.polylines(image,[polygon],True,(80,255,100),2,cv2.LINE_AA)
    x,y=np.min(polygon.reshape(-1,2),axis=0)
    label='RGB outline'+(' ~%dmm'%result['median_mm'] if result.get('median_mm') is not None else '')
    cv2.putText(image,label,(int(x),max(14,int(y)-7)),
                cv2.FONT_HERSHEY_SIMPLEX,.4,(80,255,100),1,cv2.LINE_AA)
