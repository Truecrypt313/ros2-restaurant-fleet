def highlight(source,i):
    """Thin coloured ground marker and forward chevron below the scan plane."""
    rgb=('.02 .22 1', '.01 .85 .15', '1 .035 .025')[i]
    def visual(name,pose,shape,color):
        return f"""<visual name="fleet_{name}">
          <pose>{pose}</pose><cast_shadows>false</cast_shadows>
          <geometry>{shape}</geometry>
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>
          <emissive>{color} 1</emissive></material></visual>"""
    parts=visual('halo','0 0 0.008 0 0 0','<cylinder><radius>0.48</radius><length>0.003</length></cylinder>',rgb)
    for sign in (-1,1):
        parts+=visual('direction_'+str(sign+1),f'0.32 {sign*.085} .014 0 0 {-sign*.78}',
                      '<box><size>.275 .054 .003</size></box>','1 1 1')
    key='<link name="base_link">'
    assert source.count(key)==1
    return source.replace(key,key+parts)
