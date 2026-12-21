"""An isolated transverse white band in the current calibrated camera floor."""
import math
import numpy as np


def stripe(finder):
    """Return centre X, centre Y and forward-normal angle relative to the camera.

    Work on the existing binary image. A longitudinal curb can touch the ends
    of the stripe. Only columns with a bounded run and dark margins vote.
    """
    ds = finder.RES
    top = max(0, int((finder.X1-.515)/ds))
    left = max(0, int((finder.Y1-.165)/ds))
    right = int((finder.Y1+.165)/ds)
    visible = finder.floor_visible[top:,left:right]
    white = (finder.floor_white[top:,left:right] > 0) & visible
    change = np.diff(white.astype(np.int8), axis=0)
    cols, before = np.nonzero((change == 1).T)
    if len(cols) < 21 or len(cols)>480:
        return None
    rows = before+1
    x = rows[:,None]+np.arange(10)
    samples = white[x.clip(max=white.shape[0]-1), cols[:,None]]
    length = (~samples).argmax(axis=1)
    after = rows+length
    use = ((length >= 3) & (length <= 8) & (rows >= 3)
           & (after+2 < white.shape[0]))
    if use.sum() < 21:
        return None
    a,b,c = rows[use],after[use],cols[use]
    margin = np.stack((a-3,a-2,a-1,b,b+1,b+2))
    use = np.all(visible[margin,c] & ~white[margin,c],axis=0)
    if use.sum() < 21:
        return None
    xs = finder.X1 - ds*(top + .5*(a+b))[use]
    ys = finder.Y1 - ds*(left + c[use] + .5)
    # Find a near-perpendicular, dense stripe without joining two different
    # ranges across a zebra crossing. Refine its normal with real centres.
    best, other = None, []
    for slope in (-.20,-.10,0.,.10,.20):
        offset = xs-slope*ys
        buckets = np.rint(offset/.005).astype(int)
        bins = np.bincount(buckets,minlength=120)
        votes = np.convolve(bins,(1,1,1,1,1),mode='same')
        peaks = np.flatnonzero((votes>=21) & (votes>=np.roll(votes,1)) & (votes>np.roll(votes,-1)))
        for peak in peaks[:8]:
            include = np.abs(offset-peak*.005) <= .0125
            y,x = ys[include],xs[include]
            if len(y)<21 or np.ptp(y)<.118 or np.ptp(y)>.224:
                continue
            if y.min() > -.036 or y.max() < .036 or np.diff(np.sort(y)).max() > .024:
                continue
            dy = y-y.mean()
            m = float(dy @ (x-x.mean()) / (dy @ dy))
            delta = x - m*y
            intercept = float(np.median(delta))
            error = float(np.sqrt(np.mean((delta-intercept)**2)))
            if not (.165 <= intercept <= .49 and abs(m)<.25 and error<.0058
                    and len(y)*ds > .76*np.ptp(y)):
                continue
            mid = float((y.max()+y.min())/2)
            score = (len(y), -error)
            other.append(intercept)
            if best is None or score > best[0]:
                best = score,(intercept+m*mid,mid,-math.atan(m))
    if not best or max(other)-min(other)>.036:
        return None
    return best[1]
